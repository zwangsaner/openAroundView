#version 330 core
in vec3 n;
in vec3 p;
in vec3 base;
in vec2 paintUV;
uniform vec3 eye;
uniform sampler2D paint;
// Only the cockpit sets alpha. Other clients retain the mesh materials.
uniform vec4 bodyFinish;
uniform sampler2D terrain;
uniform sampler2D chassisDepth;
uniform vec2 vehicleHalfExtent;
uniform vec4 historyMapping;
uniform bool useHistory;
uniform float historyVisibility;
uniform vec4 groundRay;
flat in float opacity;
out vec4 color;
void main() {
    float alpha = opacity;
    if (useHistory) {
        // Test the road behind the pixel instead of the vertical projection
        // of an overhanging mirror or bumper. The same ray works in both views.
        vec2 road = (p.xy * groundRay.z - p.z * groundRay.xy) / (groundRay.z - p.z * groundRay.w);
        vec2 uv = .5 + .5 * road.yx / vehicleHalfExtent.yx;
        float observed = texture(terrain, historyMapping.xy - road.yx * historyMapping.zw).a;
        if (any(greaterThan(abs(road), vehicleHalfExtent)) || texture(chassisDepth, uv).r == 0.0)
            observed = 0.0;
        alpha = mix(1.0, opacity, observed * historyVisibility);
    }
    vec3 albedo = base * (paintUV.x >= 0.0 ? texture(paint,paintUV).rgb : vec3(1.0));
    vec3 normal = normalize(n);
    vec3 light = normalize(vec3(0.45, 0.55, 1.0));
    vec3 v = normalize(eye-p);
    float diffuse = 0.35 + 0.46*max(dot(normal, light),0.0) + 0.18*max(normal.z,0.0);
    float sheen = 0.12*pow(max(dot(normal,normalize(light+v)),0.0),32.0);
    float rim = .035 * pow(1.0-max(dot(normal,v),0.0),3.0);
    vec3 lit = albedo*diffuse + sheen + rim;
    // VehicleMesh encodes material roles only on vertices without texture UVs.
    // Reflect two broad studio lights without sampling or tinting the video.
    if (bodyFinish.a > 0.0 && paintUV.x < 0.0) {
        int role = int(paintUV.y + .5);
        if (role == 1 || role == 2) {
            vec3 r = reflect(-v, normal);
            float strip = 1.0 - smoothstep(.0, .145, abs(r.z - .32));
            float roof = (1.0 - smoothstep(.0, .22, abs(r.x + .20))) * max(r.z, 0.0);
            vec3 sky = vec3(.63,.76,1.) * max(0., .31 + .76*r.z);
            vec3 specular = sky*.055 + vec3(1.,.94,.89) * (.20*strip + .12*roof);
            if (role == 1)
                lit = bodyFinish.rgb * (.72*diffuse + .36*sky) + specular + sheen + rim;
            else
                lit = albedo * .48 + specular * .50 + .55*rim;
        }
    }
    color = vec4(pow(clamp(lit,0.0,1.0),vec3(1.0/2.2)),alpha);
}
