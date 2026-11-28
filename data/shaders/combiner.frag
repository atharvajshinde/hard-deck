#version 450 core
// HUD combiner glass: a faint green-tinted partial reflector with a bright edge.
// The symbols themselves are drawn by hud.vert/hud.frag.
in vec3 vFragCockpitPos;
in vec2 vUV;

out vec4 FragColor;

void main() {
    vec2 edgeDist = min(vUV, 1.0 - vUV);
    float rim = 1.0 - smoothstep(0.004, 0.018, min(edgeDist.x, edgeDist.y));
    vec3 tint = mix(vec3(0.10, 0.28, 0.22), vec3(0.55, 0.70, 0.62), rim);
    float alpha = mix(0.07, 0.35, rim);
    FragColor = vec4(tint, alpha);
}
