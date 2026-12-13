#pragma once

#include "render/GL.h"

#include <glm/glm.hpp>
#include <string>
#include <unordered_map>

namespace vrc {

class Shader {
public:
    Shader() = default;
    ~Shader();
    Shader(const Shader&) = delete;
    Shader& operator=(const Shader&) = delete;

    // Each stage is assembled from the given parts after a #version line.
    bool build(const std::string& name, std::initializer_list<const char*> vsParts,
               std::initializer_list<const char*> fsParts);

    void use() const { glUseProgram(prog_); }
    GLuint id() const { return prog_; }

    GLint loc(const char* name);
    void set(const char* name, int v) { glUniform1i(loc(name), v); }
    void set(const char* name, float v) { glUniform1f(loc(name), v); }
    void set(const char* name, const glm::vec2& v) { glUniform2fv(loc(name), 1, &v[0]); }
    void set(const char* name, const glm::vec3& v) { glUniform3fv(loc(name), 1, &v[0]); }
    void set(const char* name, const glm::vec4& v) { glUniform4fv(loc(name), 1, &v[0]); }
    void set(const char* name, const glm::mat3& m) { glUniformMatrix3fv(loc(name), 1, GL_FALSE, &m[0][0]); }
    void set(const char* name, const glm::mat4& m) { glUniformMatrix4fv(loc(name), 1, GL_FALSE, &m[0][0]); }

    // Bind the "Frame" uniform block to the given binding point, if present.
    void bindFrameBlock(GLuint binding);

private:
    GLuint prog_ = 0;
    std::string name_;
    std::unordered_map<std::string, GLint> locs_;
};

}  // namespace vrc
