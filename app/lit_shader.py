"""Lit shader for the field and the robots: Ursina's lit_with_shadows_shader without the shadow map.

Ursina's shader samples a sampler2DShadow inside the p3d_LightSource struct, in a loop bounded by a uniform.
Mesa's GLSL compiler (Linux, at least 25.2, every Mesa driver) crashes with a segmentation fault (core dump)
while compiling it, on the first frame. The simulator never turns shadows on (DirectionalLight(shadows=False)):
Panda3D then binds a dummy shadow map that reads fully lit, so the shadow terms cancel out. This shader gives
the same picture without them.
"""
from ursina import color
from ursina.shader import Shader
from ursina.vec2 import Vec2
from ursina.vec3 import Vec3

lit_shader = Shader(language=Shader.GLSL, name='lit_shader', vertex='''#version 150
uniform mat4 p3d_ModelViewProjectionMatrix;
uniform mat4 p3d_ModelViewMatrix;
uniform mat4 p3d_ModelMatrix;
uniform mat3 p3d_NormalMatrix;
uniform vec2 texture_scale;
uniform vec2 texture_offset;

in vec4 vertex;
in vec3 normal;
in vec4 p3d_Color;
in vec2 p3d_MultiTexCoord0;

out vec2 texcoords;
out vec4 vertex_color;
out vec3 vertex_position;
out vec3 normal_vector;
out vec3 vertex_world_position;

void main() {
    gl_Position = p3d_ModelViewProjectionMatrix * vertex;
    vertex_position = vec3(p3d_ModelViewMatrix * vertex);
    vertex_world_position = (p3d_ModelMatrix * vertex).xyz;
    normal_vector = normalize(p3d_NormalMatrix * normal);
    texcoords = (p3d_MultiTexCoord0 * texture_scale) + texture_offset;
    vertex_color = p3d_Color;
}
''',
fragment='''#version 150
uniform struct {
    vec4 position;
    vec3 color;
} p3d_LightSource[1];

const float M_PI = 3.141592653589793;

uniform sampler2D p3d_Texture0;
uniform vec4 p3d_ColorScale;
uniform vec4 fog_color;
uniform float fog_start;
uniform float fog_end;
uniform vec3 camera_world_position;

in vec2 texcoords;
in vec4 vertex_color;
in vec3 vertex_world_position;
in vec3 normal_vector;
in vec3 vertex_position;

out vec4 fragment_color;

void main() {
    vec4 col = texture(p3d_Texture0, texcoords) * p3d_ColorScale * vertex_color;

    vec3 diff = p3d_LightSource[0].position.xyz - vertex_position * p3d_LightSource[0].position.w;
    float NdotL = clamp(dot(normal_vector, normalize(diff)), 0.001, 1.0);
    col.rgb *= p3d_LightSource[0].color;
    col.rgb += NdotL * p3d_LightSource[0].color / M_PI;

    float t = clamp(length(vertex_world_position - camera_world_position) / (fog_end - fog_start), 0., 1.);
    col.rgb = mix(col.rgb, fog_color.rgb, t * fog_color.a);
    fragment_color = col;
}
''',
default_input={
    'texture_scale': Vec2(1, 1),
    'texture_offset': Vec2(0, 0),
    'fog_color': color.clear,
    'fog_start': 10,
    'fog_end': 100,
    'camera_world_position': Vec3.zero,
})
