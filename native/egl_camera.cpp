// Offscreen warehouse rendering and Jetson's hardware H.264 encoder.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace {
thread_local std::string error;
void check(bool ok,const std::string& text){if(!ok)throw std::runtime_error(text);}
struct Target {GLuint fbo=0, color=0, depth=0; int w=0,h=0;};
struct Stream {GstElement* pipeline=nullptr; GstAppSrc* source=nullptr; GstAppSink* sink=nullptr;};
struct Camera {
    EGLDisplay display=EGL_NO_DISPLAY; EGLContext context=EGL_NO_CONTEXT; EGLSurface surface=EGL_NO_SURFACE;
    GLuint program=0,vbo=0,atlas=0;
    int vertices=0;
    GLint pose=-1;
    Target full,wan,preview;
    Stream streams[2];
};

void init_egl(Camera& c){
    auto devices=reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    auto platform=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
    std::array<EGLDeviceEXT,8> dev{}; EGLint count=0;
    if(devices && platform && devices(dev.size(),dev.data(),&count)){
        for(int i=0;i<count;i++){
            auto display=platform(EGL_PLATFORM_DEVICE_EXT,dev[i],nullptr);
            if(display!=EGL_NO_DISPLAY && eglInitialize(display,nullptr,nullptr)){
                const auto vendor=std::string(eglQueryString(display,EGL_VENDOR));
                if(vendor.find("NVIDIA")!=std::string::npos){c.display=display;break;}
                eglTerminate(display);
            }
        }
    }
    if(c.display==EGL_NO_DISPLAY){
        c.display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
        check(eglInitialize(c.display,nullptr,nullptr),"EGL could not open the GPU display");
    }
    const EGLint attrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_ES3_BIT,
                          EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_NONE};
    EGLConfig cfg; EGLint n=0;
    check(eglChooseConfig(c.display,attrs,&cfg,1,&n) && n,"No EGL pbuffer config");
    eglBindAPI(EGL_OPENGL_ES_API);
    const EGLint version[]={EGL_CONTEXT_CLIENT_VERSION,3,EGL_NONE};
    c.context=eglCreateContext(c.display,cfg,EGL_NO_CONTEXT,version);
    const EGLint size[]={EGL_WIDTH,1,EGL_HEIGHT,1,EGL_NONE};
    c.surface=eglCreatePbufferSurface(c.display,cfg,size);
    check(eglMakeCurrent(c.display,c.surface,c.surface,c.context),"Could not activate GLES 3 context");
    const char* gpu=reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    check(gpu && std::string(gpu).find("llvmpipe")==std::string::npos,"Software GL cannot supply the camera");
    fprintf(stderr,"Fielddeck camera GPU: %s\n",gpu);
}
GLuint compile(GLenum stage,const char* text){
    GLuint shader=glCreateShader(stage);
    glShaderSource(shader,1,&text,nullptr);glCompileShader(shader);
    GLint ok=0;glGetShaderiv(shader,GL_COMPILE_STATUS,&ok);
    if(!ok){char log[4096]={};glGetShaderInfoLog(shader,sizeof(log),nullptr,log);glDeleteShader(shader);throw std::runtime_error(log);}
    return shader;
}
void target(Target& t,int w,int h,bool depth){
    t.w=w;t.h=h;
    glGenFramebuffers(1,&t.fbo);glBindFramebuffer(GL_FRAMEBUFFER,t.fbo);
    glGenRenderbuffers(1,&t.color);glBindRenderbuffer(GL_RENDERBUFFER,t.color);
    glRenderbufferStorage(GL_RENDERBUFFER,GL_RGBA8,w,h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_RENDERBUFFER,t.color);
    if(depth){
        glGenRenderbuffers(1,&t.depth);glBindRenderbuffer(GL_RENDERBUFFER,t.depth);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_DEPTH_COMPONENT24,w,h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER,GL_DEPTH_ATTACHMENT,GL_RENDERBUFFER,t.depth);
    }
    check(glCheckFramebufferStatus(GL_FRAMEBUFFER)==GL_FRAMEBUFFER_COMPLETE,"Incomplete camera framebuffer");
}
void init_scene(Camera& c,const float* mesh,int count,const uint8_t* pixels,int rows,const char* vs,const char* fs,float z){
    auto vertex=compile(GL_VERTEX_SHADER,vs), fragment=compile(GL_FRAGMENT_SHADER,fs);
    c.program=glCreateProgram();glAttachShader(c.program,vertex);glAttachShader(c.program,fragment);
    glLinkProgram(c.program);glDeleteShader(vertex);glDeleteShader(fragment);
    GLint linked=0;glGetProgramiv(c.program,GL_LINK_STATUS,&linked);check(linked,"Camera shader linkage failed");
    glUseProgram(c.program);c.pose=glGetUniformLocation(c.program,"camera");
    glUniform1f(glGetUniformLocation(c.program,"cameraHeight"),z);
    glUniform1f(glGetUniformLocation(c.program,"labelCount"),rows);
    glUniform1i(glGetUniformLocation(c.program,"labels"),0);
    c.vertices=count;glGenBuffers(1,&c.vbo);glBindBuffer(GL_ARRAY_BUFFER,c.vbo);
    glBufferData(GL_ARRAY_BUFFER,count*11*sizeof(float),mesh,GL_STATIC_DRAW);
    constexpr int lengths[]={3,2,3,3};int off=0;
    for(int n=0;n<4;n++){glEnableVertexAttribArray(n);glVertexAttribPointer(n,lengths[n],GL_FLOAT,GL_FALSE,
        11*sizeof(float),reinterpret_cast<void*>(off*sizeof(float)));off+=lengths[n];}
    glGenTextures(1,&c.atlas);glBindTexture(GL_TEXTURE_2D,c.atlas);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGB8,256,rows*64,0,GL_RGB,GL_UNSIGNED_BYTE,pixels);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
    target(c.full,1920,1080,true);target(c.wan,960,540,false);target(c.preview,640,360,false);
    glEnable(GL_DEPTH_TEST);glClearColor(.47,.50,.50,1);
    check(glGetError()==GL_NO_ERROR,"Failed to initialize camera geometry");
}
void start_stream(Stream& st,const Target& t,int fps,int bitrate){
    const std::string spec="appsrc name=raw is-live=true format=time block=false max-buffers=2 leaky-type=downstream ! "
      "video/x-raw,format=RGBA,width="+std::to_string(t.w)+",height="+std::to_string(t.h)+",framerate="+std::to_string(fps)+"/1 ! "
      "nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h264enc control-rate=1 preset-level=1 "
      "maxperf-enable=true num-B-Frames=0 num-Ref-Frames=1 poc-type=2 profile=0 insert-vui=true "
      "copy-timestamp=true insert-sps-pps=true insert-aud=true "
      "bitrate="+std::to_string(bitrate)+" iframeinterval="+std::to_string(fps)+" idrinterval="+std::to_string(fps)+
      " ! h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au ! "
      "appsink name=encoded sync=false async=false max-buffers=8 drop=true";
    GError* err=nullptr;st.pipeline=gst_parse_launch(spec.c_str(),&err);
    if(err){std::string reason=err->message;g_error_free(err);throw std::runtime_error(reason);}
    check(st.pipeline,"Could not create Jetson H.264 pipeline");
    st.source=GST_APP_SRC(gst_bin_get_by_name(GST_BIN(st.pipeline),"raw"));
    st.sink=GST_APP_SINK(gst_bin_get_by_name(GST_BIN(st.pipeline),"encoded"));
    check(gst_element_set_state(st.pipeline,GST_STATE_PLAYING)!=GST_STATE_CHANGE_FAILURE,"NVENC pipeline did not start");
}
void close_camera(Camera* c){
    if(!c)return;
    for(auto &s:c->streams){
        if(s.pipeline)gst_element_set_state(s.pipeline,GST_STATE_NULL);
        if(s.source)gst_object_unref(s.source);
        if(s.sink)gst_object_unref(s.sink);
        if(s.pipeline)gst_object_unref(s.pipeline);
    }
    if(c->display!=EGL_NO_DISPLAY){
        eglMakeCurrent(c->display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        if(c->context!=EGL_NO_CONTEXT)eglDestroyContext(c->display,c->context);
        if(c->surface!=EGL_NO_SURFACE)eglDestroySurface(c->display,c->surface);
        eglTerminate(c->display);
    }
    delete c;
}
void read_pixels(Camera& c,const Target& t,void* destination){
    if(t.fbo!=c.full.fbo){
        glBindFramebuffer(GL_READ_FRAMEBUFFER,c.full.fbo);glBindFramebuffer(GL_DRAW_FRAMEBUFFER,t.fbo);
        glBlitFramebuffer(0,0,c.full.w,c.full.h,0,0,t.w,t.h,GL_COLOR_BUFFER_BIT,GL_LINEAR);
    }
    glBindFramebuffer(GL_READ_FRAMEBUFFER,t.fbo);
    glReadPixels(0,0,t.w,t.h,GL_RGBA,GL_UNSIGNED_BYTE,destination);
}
void feed(Camera& c,int n,uint64_t stamp){
    auto& s=c.streams[n];const auto& t=n?c.wan:c.full;
    GstBus* bus=gst_element_get_bus(s.pipeline);
    GstMessage* err=gst_bus_pop_filtered(bus,GST_MESSAGE_ERROR);gst_object_unref(bus);
    if(err){
        GError* failure=nullptr;gst_message_parse_error(err,&failure,nullptr);
        std::string reason=failure?failure->message:"NVENC pipeline error";
        if(failure)g_error_free(failure);
        gst_message_unref(err);throw std::runtime_error(reason);
    }
    auto* buf=gst_buffer_new_allocate(nullptr,t.w*t.h*4,nullptr);
    GstMapInfo map;check(gst_buffer_map(buf,&map,GST_MAP_WRITE),"NVENC input map failed");
    read_pixels(c,t,map.data);gst_buffer_unmap(buf,&map);
    GST_BUFFER_PTS(buf)=stamp;GST_BUFFER_DURATION(buf)=GST_SECOND/(n?30:60);
    check(gst_app_src_push_buffer(s.source,buf)==GST_FLOW_OK,"NVENC input closed");
}
}

extern "C" {
const char* fd_camera_error(){return error.c_str();}
Camera* fd_camera_open(const float* mesh,int count,const uint8_t* atlas,int rows,const char* vs,const char* fs,float z){
    Camera* c=new Camera;
    try{
        init_egl(*c);init_scene(*c,mesh,count,atlas,rows,vs,fs,z);
        gst_init(nullptr,nullptr);
        start_stream(c->streams[0],c->full,60,12000000);
        start_stream(c->streams[1],c->wan,30,1500000);
        return c;
    }catch(const std::exception& e){error=e.what();close_camera(c);return nullptr;}
}
void fd_camera_close(Camera* c){close_camera(c);}
int fd_camera_draw(Camera* c,float x,float y,float yaw,uint64_t stamp,int flags,uint8_t* preview){
    try{
        glBindFramebuffer(GL_FRAMEBUFFER,c->full.fbo);glViewport(0,0,c->full.w,c->full.h);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        glUniform4f(c->pose,x,y,std::cos(yaw),std::sin(yaw));glDrawArrays(GL_TRIANGLES,0,c->vertices);
        if(flags&1)feed(*c,0,stamp);
        if(flags&2)feed(*c,1,stamp);
        if(preview)read_pixels(*c,c->preview,preview);
        if(flags&4)glFinish(); // Isolated GPU benchmark waits for completed pixels.
        check(glGetError()==GL_NO_ERROR,"GPU draw or readback failed");
        return 1;
    }catch(const std::exception& e){error=e.what();return 0;}
}
size_t fd_camera_pull(Camera* c,int profile,uint64_t* stamp,void** data,int timeout_ms){
    auto* sample=gst_app_sink_try_pull_sample(c->streams[profile].sink,timeout_ms*GST_MSECOND);
    if(!sample)return 0;
    auto* buf=gst_sample_get_buffer(sample);gsize length=0;
    gst_buffer_extract_dup(buf,0,gst_buffer_get_size(buf),data,&length);*stamp=GST_BUFFER_PTS(buf);
    gst_sample_unref(sample);return length;
}
void fd_camera_free(void* data){g_free(data);}
}
