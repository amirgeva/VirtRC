#include "render/Shader.h"

#include <cstdio>
#include <vector>

namespace vrc {

Shader::~Shader() {
    if (prog_) glDeleteProgram(prog_);
}

static GLuint compileStage(GLenum type, const std::string& src, const std::string& name) {
    GLuint s = glCreateShader(type);
    const char* p = src.c_str();
    glShaderSource(s, 1, &p, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetShaderiv(s, GL_INFO_LOG_LENGTH, &len);
        std::vector<char> log(static_cast<size_t>(len) + 1);
        glGetShaderInfoLog(s, len, nullptr, log.data());
        std::fprintf(stderr, "Shader '%s' (%s) failed to compile:\n%s\n", name.c_str(),
                     type == GL_VERTEX_SHADER ? "vertex" : "fragment", log.data());
        glDeleteShader(s);
        return 0;
    }
    return s;
}

bool Shader::build(const std::string& name, std::initializer_list<const char*> vsParts,
                   std::initializer_list<const char*> fsParts) {
    name_ = name;
    std::string vs = "#version 330 core\n", fs = "#version 330 core\n";
    for (const char* p : vsParts) vs += p;
    for (const char* p : fsParts) fs += p;
    GLuint v = compileStage(GL_VERTEX_SHADER, vs, name);
    GLuint f = compileStage(GL_FRAGMENT_SHADER, fs, name);
    if (!v || !f) return false;
    prog_ = glCreateProgram();
    glAttachShader(prog_, v);
    glAttachShader(prog_, f);
    glLinkProgram(prog_);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(prog_, GL_LINK_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetProgramiv(prog_, GL_INFO_LOG_LENGTH, &len);
        std::vector<char> log(static_cast<size_t>(len) + 1);
        glGetProgramInfoLog(prog_, len, nullptr, log.data());
        std::fprintf(stderr, "Shader '%s' failed to link:\n%s\n", name.c_str(), log.data());
        return false;
    }
    return true;
}

GLint Shader::loc(const char* name) {
    auto it = locs_.find(name);
    if (it != locs_.end()) return it->second;
    GLint l = glGetUniformLocation(prog_, name);
    locs_[name] = l;
    return l;
}

void Shader::bindFrameBlock(GLuint binding) {
    GLuint idx = glGetUniformBlockIndex(prog_, "Frame");
    if (idx != GL_INVALID_INDEX) glUniformBlockBinding(prog_, idx, binding);
}

}  // namespace vrc
