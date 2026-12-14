#version 330 core
in vec2 tex;
out vec4 color;
uniform sampler2DArray lookup;
uniform sampler2DArray luma;
uniform sampler2DArray chroma;
uniform sampler2D flatImage;
uniform sampler2DArray studio;
uniform int side;
uniform int mode;
uniform bool night;
uniform bool nv12;
uniform vec4 camera;
uniform vec2 footprint;
uniform vec3 wheelCenters[4];
uniform vec3 framing;
void main(){
    if(mode == 0){
        vec2 crop = min(vec2(camera.w * .5, 2. / camera.w), vec2(1.));
        vec3 plate = texture(studio, vec3((tex - .5) * crop + .5, night ? 1. : 0.)).rgb;
        float lum = dot(plate, vec3(.299, .587, .114));
        float vig = smoothstep(1.1, .15, length((tex - vec2(.55, .48)) * vec2(1.05, 1.0)));
        vec3 sky = night
            ? mix(vec3(.062, .065, .076), vec3(.145, .152, .172), clamp(lum * .75 + .18 * vig, 0., 1.))
            : mix(vec3(.875, .886, .906), vec3(.980, .984, .992), clamp(lum * .68 + .26 * vig, 0., 1.));
        vec2 uv = vec2(tex.x,1.-tex.y);
        vec4 car = texture(flatImage,uv);
        // Intersect the actual showroom camera ray with the floor. Keep the
        // soft footprint attached to the tyres while orbiting and zooming.
        vec3 right = vec3(-sin(camera.x), cos(camera.x), 0.);
        vec3 eye = vec3(cos(camera.x)*cos(camera.y),sin(camera.x)*cos(camera.y),sin(camera.y));
        vec2 xy = (uv-framing.xy)*2.*vec2(camera.w,1.)*framing.z;
        vec3 ray = -eye+xy.x*right+xy.y*cross(eye,right);
        vec3 origin = eye*camera.z+vec3(0.,0.,.77);
        vec2 point = origin.xy-ray.xy*origin.z/min(ray.z,-.0001);
        vec2 d=abs(point)-footprint+vec2(.85,.61);
        float dist = length(max(d,0.)) + min(max(d.x,d.y),0.)-.48;
        float shade = (night ? .42 : .24)*(1.-smoothstep(-.30,.30,dist))
                      + (night ? .25 : .14)*(1.-smoothstep(-.75,.92,dist));
        float contact=1.;
        for(int i=0;i<4;i++) {
            if(wheelCenters[i].z > 0.)
                contact=min(contact,length((point-wheelCenters[i].xy)*vec2(1.,1.45)));
        }
        sky *= 1.-shade-(night ? .22 : .16)*(1.-smoothstep(.02,.38,contact));
        color=vec4(car.rgb+sky*(1.-car.a),1.);
        return;
    }
    vec3 q = vec3(tex,side);
    if(mode == 5 || mode == 6 || mode == 10){
        q=texture(lookup,vec3(tex,side+(mode==6?4:0))).rgb;
        if(q.x<0. || q.y<0.) {color=vec4(0.,0.,0.,1.);return;}
    }
    vec3 rgb=texture(luma,q).rgb;
    if(nv12){
        float y=1.164384*(rgb.r-16./255.);
        vec2 uv=texture(chroma,q).rg-vec2(128./255.);
        rgb=vec3(y+1.596027*uv.y,y-.391762*uv.x-.812968*uv.y,y+2.017232*uv.x);
    }
    if(mode==6 && abs(abs(tex.x-.5)-1./6.)<.0015) rgb=vec3(.16);
    color=vec4(rgb,1.);
}
