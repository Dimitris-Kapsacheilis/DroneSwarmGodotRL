shader_type spatial;
render_mode unshaded, shadows_disabled;

uniform float cooling_since_upload = 0.0;
varying float heat_at_upload;

void vertex() {
	heat_at_upload = INSTANCE_CUSTOM.x;
}

void fragment() {
	float heat = clamp(heat_at_upload - cooling_since_upload, 0.0, 1.0);
	if (heat <= 0.002) {
		discard;
	}
	ALBEDO = mix(vec3(0.10, 0.40, 0.95), vec3(1.0, 0.38, 0.07), heat);
	ALPHA = heat * 0.82;
}
