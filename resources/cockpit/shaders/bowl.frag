#version 330 core
in vec2 st;
in vec2 ground;
in float roadTone;
out vec4 color;
uniform sampler2DArray maps;
uniform sampler2DArray nearUV;
uniform sampler3D nearWeights;
uniform float groundMargin;
uniform float steerFraction;
uniform sampler2DArray images;
uniform sampler2DArray chroma;
uniform bool planarVideo;
uniform bool nv12Video;
uniform vec2 transition;
uniform vec3 gain[4];
uniform sampler2D terrain;
uniform sampler2D chassisDepth;
uniform vec4 historyMapping;
uniform vec2 vehicleHalfExtent;
uniform float historyFeather;
uniform float shadowStrength;
uniform vec3 wheelContact; // Hub xy and tyre radius in metres. Zero disables the contact shadow.
uniform bool useHistory;
uniform float historyVisibility;
uniform bool inboard;
uniform sampler2DArray sceneCells;
uniform bool useScene;
uniform int invalidCameras;
uniform vec2 gridScale;

vec4 rejectAt(ivec2 cell, vec4 available) {
    cell = clamp(cell, ivec2(0), textureSize(sceneCells, 0).xy - 1);
    int bits = int(round(texelFetch(sceneCells, ivec3(cell, 0), 0).r * 255.0));
    ivec4 mask = ivec4(1, 2, 4, 8);
    vec4 donors = vec4(notEqual(ivec4(bits >> 4) & mask, ivec4(0)));
    if (dot(available, donors) <= 1e-5) return vec4(0.);
    return vec4(notEqual(ivec4(bits) & mask, ivec4(0)));
}

vec4 groundWeights(vec4 weights, float flatPart) {
    for (int i = 0; i < 4; ++i)
        if ((invalidCameras & (1 << i)) != 0) weights[i] = 0.;
    vec2 uv = vec2(.5) - ground.yx * gridScale;
    if (!useScene || flatPart <= 0. || any(lessThan(uv, vec2(0.))) || any(greaterThan(uv, vec2(1.))))
        return weights;
    vec2 pos = uv * vec2(textureSize(sceneCells, 0).xy) - .5;
    ivec2 p = ivec2(floor(pos));
    vec2 f = fract(pos);
    vec4 reject = mix(mix(rejectAt(p, weights), rejectAt(p + ivec2(1, 0), weights), f.x),
                      mix(rejectAt(p + ivec2(0, 1), weights), rejectAt(p + ivec2(1), weights), f.x), f.y);
    vec4 selected = weights * (1. - .98 * flatPart * reject);
    // Preserve the geometric support used to shade the near-field boundary.
    return selected * (dot(weights, vec4(1.)) / max(dot(selected, vec4(1.)), 1e-8));
}

vec3 cameraColor(vec2 sensor, int i) {
    vec3 pixel = textureLod(images, vec3(sensor, i), 0.0).rgb;
    if (!planarVideo && !nv12Video) return pixel;
    // The board encodes limited-range BT.601. U and V have half resolution.
    float y = 1.164384 * (pixel.r - 16.0 / 255.0);
    vec2 uv = nv12Video ? textureLod(chroma, vec3(sensor, i), 0.0).rg
                        : vec2(textureLod(chroma, vec3(sensor, 2*i), 0.0).r, textureLod(chroma, vec3(sensor, 2*i+1), 0.0).r);
    float u = uv.x - 128.0 / 255.0;
    float v = uv.y - 128.0 / 255.0;
    return clamp(vec3(y + 1.596027*v, y - 0.391762*u - 0.812968*v, y + 2.017232*u), 0.0, 1.0);
}

vec4 sampleHistory() {
    return texture(terrain, historyMapping.xy - ground.yx * historyMapping.zw);
}

vec3 sampleNearGround() {
    vec2 uv = .5 + .5 * ground.yx / (vehicleHalfExtent.yx + groundMargin);
    float levels = float(textureSize(nearWeights, 0).z);
    float level = .5 + .5 * steerFraction * (levels - 1.) / levels;
    vec4 weights = groundWeights(textureLod(nearWeights, vec3(uv, level), 0.), 1.);
    vec2 halfTexel = .5 / vec2(textureSize(images, 0).xy);
    vec3 sum = vec3(0.);
    vec3 lo = vec3(1.), hi = vec3(0.);
    vec3 strong = vec3(0.);
    float total = 0., strongTotal = 0.;
    for (int i = 0; i < 4; ++i) {
        float w = weights[i];
        if (w <= 0.) continue;
        vec2 sensor = textureLod(nearUV, vec3(uv, i), 0.).rg + halfTexel;
        vec3 sampleRGB = clamp(cameraColor(sensor, i) * gain[i], 0., 1.);
        lo = min(lo, sampleRGB);
        hi = max(hi, sampleRGB);
        total += w;
        sum += w * sampleRGB;
        float decisive = w * w * w;
        strong += decisive * sampleRGB;
        strongTotal += decisive;
    }
    // Keep the weight field continuous at ties. Increase preference for
    // the better view only when the two observations disagree.
    float conflict = smoothstep(.065, .22, dot(hi - lo, vec3(.299, .587, .114)));
    vec3 groundColor = mix(sum / max(total, 1e-6), strong / max(strongTotal, 1e-6), conflict);
    // An unobservable contact area has no camera donor. Never extend a
    // marking or old pavement through a blind strip outside the vehicle.
    return mix(vec3(roadTone * (1. - shadowStrength)), groundColor, smoothstep(.0, .45, total));
}
vec3 sampleBowl(vec2 coords) {
    float height = float(textureSize(maps, 0).y);
    vec2 uv = vec2(coords.x, (coords.y * (height-1.0) + 0.5) / height);
    float outer = smoothstep(transition.x, transition.y, coords.y);
    // The camera maps are sparse. Avoid reading and converting Y/UV from
    // cameras with no contribution, especially on the flat road.
    vec2 halfTexel = 0.5 / vec2(textureSize(images, 0).xy);
    vec3 rgb[4];
    vec4 weights;
    int best = 0;
    for (int i=0; i<4; ++i) {
        vec4 lookup = texture(maps, vec3(uv, i));
        weights[i] = lookup.b;
        if (lookup.b <= 0.0 || (invalidCameras & (1 << i)) != 0) {
            rgb[i] = vec3(0.0);
            continue;
        }
        // The exporter expresses coordinates in source pixels divided by image size.
        vec2 sensor = lookup.rg / max(lookup.a, 0.00001) + halfTexel;
        rgb[i] = clamp(cameraColor(sensor, i) * gain[i], 0.0, 1.0);
    }
    weights = groundWeights(weights, 1. - outer);
    for (int i = 1; i < 4; ++i)
        if (weights[i] > weights[best]) best = i;
    vec3 sum = vec3(0.0);
    float total = 0.0;
    if (outer == 0.0) {
        for (int i=0; i<4; ++i) {
            sum += weights[i] * rgb[i];
            total += weights[i];
        }
        return total > 1e-8 ? sum / total : vec3(0.10, 0.12, 0.13);
    }
    for (int i=0; i<4; ++i) {
        if (weights[i] <= 0.0) continue;
        float disagreement = dot(abs(rgb[i] - rgb[best]), vec3(85.0));
        float w = pow(weights[i], 1.0 + 0.9 * outer);
        // Ease through equal-confidence seams; assigning a hard winner here
        // produces a visible cut even for a small remaining disparity.
        float lead = (weights[best] - weights[i]) / max(weights[best], 0.00001);
        w *= 1.0 - 0.985 * outer * smoothstep(0.0, 0.14, lead) * smoothstep(8.0, 30.0, disagreement);
        sum += w * rgb[i];
        total += w;
    }
    return total > 1e-8 ? sum / total : vec3(0.10, 0.12, 0.13);
}

void main() {
    // The full exterior, including the bumper shadow, belongs to the
    // current cameras. Never brighten it with old, sunlit pavement.
    if (!inboard) {
        vec2 excess = abs(ground) - vehicleHalfExtent;
        float distanceM = max(excess.x, excess.y);
        if (groundMargin > 0. && distanceM < groundMargin) {
            vec3 road = sampleNearGround();
            float blend = smoothstep(.70 * groundMargin, groundMargin, distanceM);
            if (blend > 0.) road = mix(road, sampleBowl(st), blend);
            color = vec4(road, 1.);
            return;
        }
        color = vec4(sampleBowl(st), 1.0);
        return;
    }
    // The calibrated bowl has a rectangular opening. Only the part
    // inside the lower GLB silhouette can reveal historical pavement.
    vec2 uv = 0.5 + 0.5 * ground.yx / vehicleHalfExtent.yx;
    float depth = texture(chassisDepth, uv).r;
    float rear = 1.0 - smoothstep(0.22, 0.70, ground.x + vehicleHalfExtent.x);
    float blendEnd = historyFeather * mix(0.82, 1.85, rear);
    float fade = smoothstep(0.09 * rear, blendEnd, depth);
    vec4 history = useHistory ? sampleHistory() * historyVisibility : vec4(0.0);
    vec3 rim = vec3(0.0);
    if (depth < max(0.13, blendEnd)) {
        if (groundMargin > 0.)
            rim = sampleNearGround();
        else
            rim = sampleBowl(vec2(st.x / max(1.0 - st.y, 1e-5), 0.0));
    }
    float shadow = shadowStrength * smoothstep(0.0, 0.18, depth);
    vec3 neutral = vec3(roadTone * (1.0 - shadow));
    vec3 fallback = mix(rim, neutral, smoothstep(0.06 * rear, mix(0.13, blendEnd, rear), depth));
    // History is premultiplied. Unknown cells retain the normal vehicle
    // shadow, never the black storage value of an invalid observation.
    vec3 road = (1.0 - history.a) * fallback +
                (1.0 - fade) * history.a * rim + fade * history.rgb;
    // Only shade the reconstructed ground inside the car. Fade to the
    // unmodified camera image before the rim of the fill mesh.
    if (wheelContact.z > 0.0) {
        vec2 d = (ground - wheelContact.xy) / wheelContact.z;
        float contact = 1.0 - smoothstep(0.10, 0.78, length(d));
        road *= 1.0 - min(0.7, shadowStrength * 1.8) * contact * smoothstep(0.0, 0.08, depth);
    }
    color = vec4(road, 1.0);
}
