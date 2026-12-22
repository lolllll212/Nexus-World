shader_type spatial;
render_mode blend_mix, depth_draw_opaque, cull_disabled;

// Infinite fading grid floor: anti-aliased 1 m minor lines and 10 m
// major lines in world space, fading to the base colour with distance
// from the camera so a finite plane reads as endless.

uniform vec4 base_color : source_color = vec4(0.07, 0.08, 0.12, 1.0);
uniform vec4 minor_color : source_color = vec4(0.22, 0.48, 0.78, 1.0);
uniform vec4 major_color : source_color = vec4(0.42, 0.72, 1.0, 1.0);
uniform float cell_size = 1.0;
uniform float major_every = 10.0;
uniform float fade_start = 45.0;
uniform float fade_end = 230.0;

varying vec3 world_pos;

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

float grid_line(vec2 p, float size) {
	vec2 coord = p / size;
	vec2 grid = abs(fract(coord - 0.5) - 0.5) / fwidth(coord);
	float line = min(grid.x, grid.y);
	return 1.0 - min(line, 1.0);
}

void fragment() {
	vec2 p = world_pos.xz;
	float minor = grid_line(p, cell_size);
	float major = grid_line(p, cell_size * major_every);
	float dist = length(world_pos - CAMERA_POSITION_WORLD);
	float fade = 1.0 - smoothstep(fade_start, fade_end, dist);
	vec3 col = base_color.rgb;
	col = mix(col, minor_color.rgb, minor * 0.5 * fade);
	col = mix(col, major_color.rgb, major * 0.85 * fade);
	ALBEDO = col;
	ROUGHNESS = 0.96;
	METALLIC = 0.0;
}
