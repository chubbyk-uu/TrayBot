#define GL_GLEXT_PROTOTYPES
#include "tb/gpu.hpp"
#include "tb/design.hpp"
#include <GL/gl.h>
#include <GL/glext.h>
#include <vector>
namespace traybot {
namespace {
using V = Eigen::Vector3f;
using Matrix = Eigen::Matrix4f;
constexpr int resolution = 1536;
constexpr char vertex[] = R"glsl(#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in mat4 model;
layout(location=6) in vec4 color;
layout(location=7) in vec2 style;
uniform mat4 camera;
uniform mat4 light;
out vec3 n;
out vec3 loc;
out vec3 world;
out vec4 tint;
out vec2 surface;
out vec3 shadow;
void main(){
 vec4 point=model*vec4(position,1);
 gl_Position=camera*point;
 world=point.xyz;
 n=normalize(transpose(inverse(mat3(model)))*normal);
 loc=position;tint=color;surface=style;
 shadow=(light*point).xyz*0.5+0.5;
}
)glsl";
constexpr char fragment[] = R"glsl(#version 330 core
in vec3 n,loc,world,shadow;
in vec4 tint;
in vec2 surface;
uniform vec3 eye;
uniform sampler2DShadow depthMap;
uniform bool arena;
float paint(float sdf, float halfWidth) {
    float aa=max(.001,fwidth(sdf));
    return 1.-smoothstep(halfWidth-aa,halfWidth+aa,abs(sdf));
}
vec3 markings(vec3 base) {
    vec2 p=world.xy;
    vec3 white=vec3(.72,.81,.81), amber=vec3(.99,.65,.24), teal=vec3(.18,.77,.72);
    float dash=1.-smoothstep(.28,.31,abs(fract(p.x)-.5));
    float y=abs(p.y);
    if(p.y>=24.) {
        vec3 zone=p.x<-10.?teal:(p.x<10.?vec3(.33,.59,.93):amber);
        base=mix(base,zone,.34);
        base=mix(base,white,.85*paint(abs(p.x)-10.,.04));
        base=mix(base,white,.68*paint(p.y-27.,.026)*dash);
    } else if(y>=8. && y<=28.) {
        float lane=mod(y,4.)-2.;
        vec3 stripe=p.y>0.?teal:amber;
        base=mix(base,stripe,.18+.04*floor((p.x+25.)/10.));
        base=mix(base,stripe,.92*paint(abs(lane)-1.89,.04));
        base=mix(base,white,.69*paint(lane,.023)*dash);
        base=mix(base,white,.72*paint(mod(p.x+5.,10.),.05));
        // Paired approach chevrons and graded transverse distance marks.
        float u=mod(p.x+25.,10.);
        float tick=paint(u-.62+.48*abs(lane),.05)*step(abs(lane),.65);
        base=mix(base,white,.77*tick);
        base=mix(base,amber,paint(p.x+24.,.046));
    } else if(y<8.) {
        float r=length(p-vec2(-16.,0.));
        float ring=max(paint(r-5.,.037),paint(r-5.8,.023));
        float wave=paint(p.y-3.*sin((p.x-3.)*.54),.042)*smoothstep(2.,4.,p.x)*(1.-smoothstep(25.,27.,p.x));
        base=mix(base,teal,.8*max(ring,wave));
        base=mix(base,white,.66*paint(p.y,.022)*dash);
        base=mix(base,amber,.9*paint(y-7.85,.035));
    }
    return mix(base,amber,.95*paint(max(abs(p.x),y)-29.6,.08));
}
out vec4 rgba;
float grid(float pitch){
 vec2 v=world.xy/pitch;
 vec2 edges=abs(fract(v+.5)-.5)/max(fwidth(v),vec2(.00001));
 return 1.-smoothstep(.15,1.,min(edges.x,edges.y));
}
float visibility(float ndl){
 if(any(greaterThan(abs(shadow.xy-.5),vec2(.498))))return 1.;
 float f=0.;
 for(int i=-1;i<=1;++i)for(int j=-1;j<=1;++j)
   f+=texture(depthMap,shadow+vec3(vec2(i,j)*.00085,-.0008-.002*(1.-ndl)));
 return f/9.;
}
void main(){
 if(surface.x<-.5){rgba=tint;return;}
 vec3 N=normalize(n);
 vec3 V=normalize(eye-world);
 vec3 L=normalize(vec3(0.6,-0.5,1));
 float ndl=max(dot(N,L),0.);
 float vis=visibility(ndl);
 vec3 base=tint.rgb;
 if(surface.y<1.5){
    base=mix(vec3(.180,.242,.301),vec3(.258,.332,.40),grid(.25));
    base+=vec3(.033,.04,.047)*grid(1.);
    if(surface.y>.5){
       float rise=smoothstep(.001,.010,abs(world.z));
       float edge=smoothstep(.02,.25,length(N.xy));
       float stripe=1.-smoothstep(.0,.014,abs(abs(world.y)-.62));
       vec3 material=world.z>0.?vec3(.24,.42,.42):vec3(.12,.26,.41);
       base=mix(base,material+.07*grid(.25),.74*rise);
       base+=.095*vec3(1.,.83,.64)*edge;
       base*=.74+.37*ndl;
       base=mix(base,vec3(.96,.59,.24),smoothstep(.32,.7,length(N.xy))*.85);
       if(arena) base=markings(base);
       else base=mix(base,vec3(.57,.69,.75),.52*stripe);
    }
    base*=.70+.30*vis;
    float fog=smoothstep(2.,arena ? 16. : 9.,distance(eye,world));
    rgba=vec4(mix(base,vec3(.085,.135,.19),fog),1.);return;
 }
 if(surface.y>4.5&&surface.y<5.5&&tint.r<.07&&abs(loc.z)<.999){
    float tread=sin(atan(loc.y,loc.x)*56.+abs(loc.z)*1.8);
    base+=.038*smoothstep(.6,.9,tread);
 }
 float rim=pow(1.-max(dot(N,V),0.),3.);
 float spec=pow(max(dot(N,normalize(V+L)),0.),44.);
 float sky=clamp(N.z*.5+.5,0.,1.);
 vec3 ambient=mix(vec3(.41,.48,.56),vec3(.84,.88,.92),sky);
 vec3 color=base*(ambient+vec3(.49,.46,.42)*ndl*vis+.14*max(dot(N,V),0.));
 color+=spec*surface.x*vis*.6+rim*vec3(.07,.10,.13)*(.3+surface.x);
 color+=surface.x*vec3(.038,.049,.067)*pow(sky,3.);
 // Soft highlight roll-off retains the deck shading and the ball shadow.
 vec3 highlight=max(color-.72,vec3(0));
 color=min(color,vec3(.72))+.28*(1.-exp(-highlight/.37));
 rgba=vec4(color,tint.a);
}
)glsl";
GLuint shader(GLenum type, const char *code) {
    GLuint id = glCreateShader(type);
    glShaderSource(id, 1, &code, nullptr);
    glCompileShader(id);
    GLint ok;
    glGetShaderiv(id, GL_COMPILE_STATUS, &ok);
    char err[1024]{};
    if (!ok) {
        glGetShaderInfoLog(id, sizeof err, nullptr, err);
        glDeleteShader(id);
        throw std::runtime_error(std::string("OpenGL shader: ") + err);
    }
    return id;
}
GLuint program(const char *ps) {
    GLuint vs = shader(GL_VERTEX_SHADER, vertex), fs;
    try {
        fs = shader(GL_FRAGMENT_SHADER, ps);
    } catch (...) {
        glDeleteShader(vs);
        throw;
    }
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    char err[1024]{};
    if (!ok) {
        glGetProgramInfoLog(p, sizeof err, nullptr, err);
        glDeleteProgram(p);
        throw std::runtime_error(std::string("OpenGL link: ") + err);
    }
    return p;
}
struct Vertex {
    V p, n;
};
struct Instance {
    float model[16], color[4], spec, type;
};
struct Mesh {
    Mesh() = default;
    Mesh(const Mesh &) = delete;
    Mesh &operator=(const Mesh &) = delete;
    GLuint vao{}, vertices{}, instances{};
    int count{};
    std::vector<Instance> batch;
    void init(std::vector<Vertex> points) {
        count = int(points.size());
        batch.reserve(1024);
        glGenVertexArrays(1, &vao);
        glBindVertexArray(vao);
        glGenBuffers(1, &vertices);
        glBindBuffer(GL_ARRAY_BUFFER, vertices);
        glBufferData(GL_ARRAY_BUFFER, sizeof(Vertex) * count, points.data(), GL_STATIC_DRAW);
        auto attr = [](int index, int size, int stride, int offset) {
            glEnableVertexAttribArray(index);
            glVertexAttribPointer(index, size, GL_FLOAT, GL_FALSE, stride,
                                  reinterpret_cast<void *>(intptr_t(offset)));
            if (index >= 2)
                glVertexAttribDivisor(index, 1);
        };
        attr(0, 3, sizeof(Vertex), 0);
        attr(1, 3, sizeof(Vertex), sizeof(V));
        glGenBuffers(1, &instances);
        glBindBuffer(GL_ARRAY_BUFFER, instances);
        for (int i = 0; i < 6; i++)
            attr(2 + i, i == 5 ? 2 : 4, sizeof(Instance), 16 * i);
        glBindVertexArray(0);
    }
    void append(const mjvGeom &g, V size, V pos, bool overlay = false, bool ground = false) {
        Instance instance;
        Eigen::Map<Matrix> M(instance.model);
        M.setIdentity();
        M.topLeftCorner<3, 3>() =
            Eigen::Map<const Eigen::Matrix<float, 3, 3, Eigen::RowMajor>>(g.mat) * size.asDiagonal();
        M.topRightCorner<3, 1>() = pos;
        std::copy_n(g.rgba, 4, instance.color);
        instance.spec = overlay ? -1 : g.specular;
        instance.type = ground ? float(mjGEOM_HFIELD) : float(g.type);
        batch.push_back(instance);
    }
    void upload() {
        if (batch.empty())
            return;
        glBindBuffer(GL_ARRAY_BUFFER, instances);
        glBufferData(GL_ARRAY_BUFFER, batch.size() * sizeof(Instance), batch.data(), GL_STREAM_DRAW);
    }
    void draw() const {
        if (batch.empty())
            return;
        glBindVertexArray(vao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, count, batch.size());
    }
    ~Mesh() {
        glDeleteBuffers(1, &instances);
        glDeleteBuffers(1, &vertices);
        glDeleteVertexArrays(1, &vao);
    }
};
// The compiled height field uses row-major samples starting at negative Y.
// Merge identical neighbouring columns only on flat stretches. Each non-flat
// cell retains the original vertex positions, triangle split and face normals.
std::vector<Vertex> terrain(const mjModel *m) {
    std::vector<Vertex> out;
    if (!m->nhfield)
        return out;
    require(m->nhfield == 1, "expected one road height field");
    int rows = m->hfield_nrow[0], cols = m->hfield_ncol[0];
    const auto *size = m->hfield_size;
    const float *z = m->hfield_data + m->hfield_adr[0];
    auto vertex = [&](int x, int y) {
        return V(size[0] * (2. * x / (cols - 1) - 1.), size[1] * (2. * y / (rows - 1) - 1.),
                 size[2] * z[y * cols + x]);
    };
    auto identical = [&](int x, int u) {
        for (int y = 0; y < rows; y++)
            if (z[y * cols + x] != z[y * cols + u])
                return false;
        return true;
    };
    auto triangle = [&](V a, V b, V c) {
        V n = (b - a).cross(c - a).normalized();
        out.insert(out.end(), {{a, n}, {b, n}, {c, n}});
    };
    for (int x = 0; x + 1 < cols;) {
        int u = x + 1;
        if (identical(x, u))
            while (u + 1 < cols && identical(x, u + 1))
                ++u;
        for (int y = 0; y + 1 < rows;) {
            int top = y + 1;
            // Only coalesce identical height pairs, preserving every non-flat contact facet.
            auto same = [&](int v) {
                return z[y * cols + x] == z[v * cols + x] && z[y * cols + u] == z[v * cols + u];
            };
            if (same(top))
                while (top + 1 < rows && same(top + 1))
                    ++top;
            V a = vertex(x, y), b = vertex(u, y), c = vertex(u, top), d = vertex(x, top);
            y = top;
            triangle(a, b, c);
            triangle(a, c, d);
        }
        x = u;
    }
    return out;
}
std::vector<Vertex> box() {
    std::vector<Vertex> out;
    for (int k = 0; k < 3; k++)
        for (float s : {-1.f, 1.f}) {
            V n = s * V::Unit(k), u = V::Unit((k + 1) % 3), v = s * V::Unit((k + 2) % 3);
            for (int i : {0, 1, 3, 0, 3, 2})
                out.push_back({n + ((i & 1) ? u : -u) + ((i & 2) ? v : -v), n});
        }
    return out;
}
std::vector<Vertex> cylinder(int count, bool cone = false) {
    std::vector<Vertex> out;
    V z = V::UnitZ();
    for (int i = 0; i < count; i++) {
        auto dir = [&](int j) {
            float q = float(2 * std::numbers::pi * j / count);
            return V(std::cos(q), std::sin(q), 0);
        };
        V a = dir(i), b = dir(i + 1);
        out.insert(out.end(), {{-z, -z}, {b - z, -z}, {a - z, -z}, {a - z, a}, {b - z, b}});
        if (cone)
            out.push_back({z, b});
        else
            out.insert(out.end(),
                       {{b + z, b}, {a - z, a}, {b + z, b}, {a + z, a}, {z, z}, {a + z, z}, {b + z, z}});
    }
    return out;
}
std::vector<Vertex> sphere() {
    std::vector<Vertex> out;
    for (int i = 0; i < 48; i++)
        for (int j = 0; j < 24; j++)
            for (int k : {0, 1, 3, 0, 3, 2}) {
                float yaw = float(2 * std::numbers::pi * (i + (k & 1)) / 48),
                      lat = float(std::numbers::pi * ((j + (k >> 1)) / 24. - .5));
                V n(std::cos(yaw) * std::cos(lat), std::sin(yaw) * std::cos(lat), std::sin(lat));
                out.push_back({n, n});
            }
    return out;
}
} // namespace
struct GraphicsObjects {
    GLuint main{}, depth{}, fbo{}, texture{};
    GraphicsObjects() = default;
    GraphicsObjects(const GraphicsObjects &) = delete;
    GraphicsObjects &operator=(const GraphicsObjects &) = delete;
    ~GraphicsObjects() {
        glDeleteFramebuffers(1, &fbo);
        glDeleteTextures(1, &texture);
        glDeleteProgram(main);
        glDeleteProgram(depth);
    }
};
struct Gpu::Impl : GraphicsObjects {
    Mesh boxes, cylinders, spheres, lines, tips, road;
    GLint cameraLocation, shadowCameraLocation, lightLocation, eyeLocation, arenaLocation, depthMapLocation;
    int surfaces{};
    bool arena{};
    explicit Impl(const mjModel *m) {
        main = program(fragment);
        depth = program("#version 330 core\nvoid main(){}");
        cameraLocation = glGetUniformLocation(main, "camera");
        shadowCameraLocation = glGetUniformLocation(depth, "camera");
        lightLocation = glGetUniformLocation(main, "light");
        eyeLocation = glGetUniformLocation(main, "eye");
        arenaLocation = glGetUniformLocation(main, "arena");
        depthMapLocation = glGetUniformLocation(main, "depthMap");
        surfaces = m->body_geomnum[0];
        arena = m->nhfield == 1 && mj_name2id(m, mjOBJ_GEOM, "floor_1") >= 0;
        if (m->nhfield)
            road.init(terrain(m));
        boxes.init(box());
        cylinders.init(cylinder(56));
        spheres.init(sphere());
        lines.init(cylinder(6));
        tips.init(cylinder(20, true));
        GLint savedDraw, savedRead, savedTexture;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &savedDraw);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &savedRead);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &savedTexture);
        glGenTextures(1, &texture);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, resolution, resolution, 0,
                     GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glGenFramebuffers(1, &fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, texture, 0);
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
        auto status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, savedDraw);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, savedRead);
        glBindTexture(GL_TEXTURE_2D, savedTexture);
        require(status == GL_FRAMEBUFFER_COMPLETE, "shadow buffer unavailable");
    }
    void submit(const mjvScene &s, mjrRect rect, const double *axle, double wheelRadius) {
        auto cam = mjv_averageCamera(s.camera, s.camera + 1);
        V eye = Eigen::Map<V>(cam.pos), forward = Eigen::Map<V>(cam.forward).normalized(),
          up = Eigen::Map<V>(cam.up).normalized();
        Matrix view = Matrix::Identity();
        view.block<1, 3>(0, 0) = forward.cross(up).transpose();
        view.block<1, 3>(1, 0) = up.transpose();
        view.block<1, 3>(2, 0) = -forward.transpose();
        view.topRightCorner<3, 1>() = -view.topLeftCorner<3, 3>() * eye;
        float n = cam.frustum_near, f = cam.frustum_far;
        Matrix proj = Matrix::Zero();
        proj(1, 1) = 2 * n / (cam.frustum_top - cam.frustum_bottom);
        proj(0, 0) = proj(1, 1) * rect.height / rect.width;
        proj(2, 2) = -(f + n) / (f - n);
        proj(2, 3) = -2 * f * n / (f - n);
        proj(3, 2) = -1;
        Matrix camera = proj * view, light = Matrix::Identity();
        light(0, 2) = -.6f;
        light(1, 2) = .5f;
        light(0, 3) = -axle[0] + .3f;
        light(1, 3) = -axle[1] - .25f;
        light(2, 2) = -1.2f;
        light(2, 3) = .8f;
        if (road.count || surfaces > 1) {
            float shift = axle[2] - wheelRadius;
            light(0, 3) += .6f * shift;
            light(1, 3) -= .5f * shift;
            light(2, 3) += 1.2f * shift;
        }
        for (auto mesh : {&boxes, &cylinders, &spheres, &lines, &tips, &road})
            mesh->batch.clear();
        for (int i = 0; i < s.ngeom; i++) {
            const auto &g = s.geoms[i];
            V pos = Eigen::Map<const V>(g.pos), size = Eigen::Map<const V>(g.size);
            if (g.rgba[3] == 0)
                continue;
            switch (g.type) {
            case mjGEOM_HFIELD:
                road.append(g, V::Ones(), pos);
                break;
            case mjGEOM_PLANE:
                boxes.append(g, {30, 30, .005f}, {float(axle[0]), float(axle[1]), -.005f});
                break;
            case mjGEOM_BOX:
                boxes.append(g, size, pos, false,
                             g.objtype == mjOBJ_GEOM && g.objid >= 0 && g.objid < surfaces);
                break;
            case mjGEOM_CYLINDER:
                cylinders.append(g, size, pos);
                break;
            case mjGEOM_SPHERE:
                spheres.append(g, size, pos);
                break;
            case mjGEOM_LINE:
            case mjGEOM_ARROW: {
                V dir(g.mat[2], g.mat[5], g.mat[8]);
                float length = size.z(),
                      r = size.x() * std::abs((pos - eye).dot(forward)) / (proj(1, 1) * rect.height);
                if (g.type == mjGEOM_ARROW) {
                    r = size.x();
                    float tip = std::min(4 * r, length * .25f);
                    tips.append(g, {2 * r, 2 * r, tip / 2}, pos + dir * (length - tip / 2), true);
                    length -= tip;
                }
                if (length > 1e-7f)
                    lines.append(g, {r, r, length / 2}, pos + dir * length / 2, true);
                break;
            }
            default:
                throw std::runtime_error("unsupported geometry, use --renderer native");
            }
        }
        for (auto mesh : {&boxes, &cylinders, &spheres, &lines, &tips, &road})
            mesh->upload();
        auto uniform = [](GLint location, const Matrix &m) {
            glUniformMatrix4fv(location, 1, GL_FALSE, m.data());
        };
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glDepthMask(GL_TRUE);
        glClearDepth(1);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glViewport(0, 0, resolution, resolution);
        glClear(GL_DEPTH_BUFFER_BIT);
        glUseProgram(depth);
        uniform(shadowCameraLocation, light);
        boxes.draw();
        cylinders.draw();
        spheres.draw();
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(rect.left, rect.bottom, rect.width, rect.height);
        glClear(GL_DEPTH_BUFFER_BIT);
        glUseProgram(main);
        glUniform1i(arenaLocation, arena);
        uniform(cameraLocation, camera);
        uniform(lightLocation, light);
        glUniform3fv(eyeLocation, 1, eye.data());
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, texture);
        glUniform1i(depthMapLocation, 0);
        road.draw();
        boxes.draw();
        cylinders.draw();
        spheres.draw();
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        tips.draw();
        lines.draw();
        glDepthMask(GL_TRUE);
        glBindTexture(GL_TEXTURE_2D, 0);
        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glUseProgram(0);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
    }
};
Gpu::Gpu(const mjModel *m) : data(std::make_unique<Impl>(m)) {
}
Gpu::~Gpu() = default;
void Gpu::draw(const mjvScene &s, mjrRect r, const double *x, double wheelRadius) {
    if (r.width > 0 && r.height > 0)
        data->submit(s, r, x, wheelRadius);
}
} // namespace traybot
