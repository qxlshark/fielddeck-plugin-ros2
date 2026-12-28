#version 300 es
precision highp float;
layout(location=0) in vec3 position;
layout(location=1) in vec2 texcoord;
layout(location=2) in vec3 color;
layout(location=3) in vec3 face; // material, signed axis, label atlas row
uniform vec4 camera; // x, y, cos(yaw), sin(yaw)
uniform float cameraHeight;
out vec3 world;
out vec2 uv;
flat out vec3 base;
flat out ivec3 info;
void main(){
    vec2 delta=position.xy-camera.xy;
    float forward=dot(delta,camera.zw);
    float right=dot(delta,vec2(camera.w,-camera.z));
    // Sensor row zero is the bottom GL framebuffer row, avoiding a memory flip.
    gl_Position=vec4(1.36*right,-.18*forward-2.4177778*(position.z-cameraHeight),
                     1.002002*forward-.16016016,forward);
    world=position; uv=texcoord; base=color; info=ivec3(face);
}
