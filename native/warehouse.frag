#version 300 es
precision highp float;
in vec3 world;
in vec2 uv;
flat in vec3 base;
flat in ivec3 info;
uniform sampler2D labels;
uniform float labelCount;
out vec4 outputColor;
void main(){
    int m=info.x, axis=abs(info.y);
    vec2 p=axis==1?world.yz:axis==2?world.xz:world.xy;
    float u=uv.x,v=uv.y;
    vec3 color=base;
    float light=1.1*sin(p.x*93.+p.y*151.)+.8*sin(p.x*43.-p.y*71.);
    if(m==0){ // floor
        float rd=min(abs(abs(world.y)-3.75),abs(abs(world.y)-7.5));
        float shade=world.x>-4. && world.x<16.?23.*exp(-pow(max(rd-.8,0.),2.)/.38):0.;
        light=.95*(sin(p.x*11.3+p.y*27.7)+sin(p.x*63.3-p.y*45.3))
              +5.*cos((p.x+4.65)*1.59)*exp(-pow(p.y/3.2,2.))-shade;
        if(min(mod(p.x+.8,3.8),mod(p.y+1.3,3.8))<.023)light-=12.;
        if(abs(abs(p.y)-2.38)<.042||abs(abs(p.y)-2.48)<.021)color=vec3(217,177,77);
        if(p.x>18.1&&p.x<19.5&&abs(p.y)<2.24&&mod(p.y,.49)<.21)color=vec3(183,181,149);
    }else if(m==1){ if(mod(p.y,.42)<.035)light-=6.; }
    else{
        if(m==2){
            if(mod(p.x,1.35)<.022)light-=7.;
            if(p.y<.88)light-=35.; else if(p.y<.99)light-=52.;
        }else if(m==3){
            if(abs(u-.5)<.030||(axis==3&&abs(v-.5)<.032))light+=23.;
            if(axis!=3&&u>.10&&u<.32&&v>.41&&v<.62)light+=53.-(v>.50&&v<.58&&mod(u*100.,3.)<1.?31.:0.);
        }else if(m==4){ if(mod(u*5.,1.)<.12||mod(v*3.,1.)<.09)light-=11.; }
        else if(m==5){ if(mod(p.x,.26)<.088)light-=22.; }
        else if(m==6){ if(mod(p.y,.155)<.022&&abs(u-.5)<.13)light-=18.; }
        else if(m==7){ if(v<.11||v>.87)light-=7.; }
        else if(m==8){ if(p.y>.29&&mod(p.y+p.x*.6,.43)<.15)light-=53.; }
        else if(m==9){ light+=7.*cos(p.y*56.)-(mod(p.y,.111)<.013?10.:0.); }
        else if(m==10&&axis!=3){color=texture(labels,vec2(u,(float(info.z)+1.-v)/labelCount)).rgb*255.;}
        if((m==3||m==4)&&(u<.018||u>.982||v<.026||v>.985))light-=7.;
        if(axis!=3){
            light-=7.*exp(-v*8.);
            if(m==3||m==4)light-=13.*exp(-(1.-v)*3.8);
        }
        float shading=axis==3?(info.y>0?1.06:.76):(info.y<0?(axis==1?.81:.90):.96);
        color*=m==11?1.04:shading;
    }
    outputColor=vec4(clamp((color+light)/255.,0.,1.),1.);
}
