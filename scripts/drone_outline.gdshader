shader_type spatial;
render_mode unshaded, cull_disabled, depth_test_disabled, depth_draw_never, shadows_disabled;

uniform vec4 marker_color : source_color = vec4(1.0);

void fragment() {
	float edge = 1.0 - abs(dot(normalize(NORMAL), normalize(VIEW)));
	if (edge < 0.55) {
		discard;
	}
	ALBEDO = marker_color.rgb;
	ALPHA = 0.85;
}
