#include <metal_stdlib>
using namespace metal;

struct Vertex { packed_float3 position; packed_float3 normal; packed_float3 color; };
struct Uniforms { float4x4 viewProj; int mode; };
struct Out { float4 position [[position]]; float3 normal; float3 color; };

constant float3 kLight = float3(0.35, 0.85, 0.45);

vertex Out vs(uint id [[vertex_id]], const device Vertex* v [[buffer(0)]], constant Uniforms& u [[buffer(1)]]) {
    float3 p = float3(v[id].position);
    Out o;
    o.normal = float3(v[id].normal);
    o.color = float3(v[id].color);
    if (u.mode == 1) {                       // project onto the floor along the light
        float3 L = normalize(kLight);
        p -= L * (max(p.y, 0.0) / L.y);
        p.y = 0.002;
        o.color = float3(0.27, 0.27, 0.28);
        o.normal = float3(0);
    }
    o.position = u.viewProj * float4(p, 1);
    if (u.mode == 2) o.position.z *= 0.05;
    return o;
}

fragment float4 fs(Out in [[stage_in]]) {
    if (length_squared(in.normal) < 0.01) return float4(in.color, 1);
    float3 n = normalize(in.normal);
    float light = 0.45 + 0.15 * n.y + 0.5 * max(0.0, dot(n, normalize(kLight)));
    return float4(in.color * light, 1);
}
