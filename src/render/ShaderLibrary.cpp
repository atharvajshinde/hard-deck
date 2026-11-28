#include "render/ShaderLibrary.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace Render {

namespace {

std::string& overrideDir() {
    static std::string dir = [] {
        const char* env = std::getenv("HARDDECK_SHADER_DIR");
        return env ? std::string(env) : std::string{};
    }();
    return dir;
}

std::unordered_map<std::string, std::string>& diskCache() {
    static std::unordered_map<std::string, std::string> cache;
    return cache;
}

} // namespace

void ShaderLibrary::setOverrideDirectory(std::string dir) {
    overrideDir() = std::move(dir);
    diskCache().clear();
}

std::string_view ShaderLibrary::get(std::string_view name) {
    if (!overrideDir().empty()) {
        std::string key(name);
        auto& cache = diskCache();
        if (auto it = cache.find(key); it != cache.end()) {
            return it->second;
        }
        std::ifstream file(overrideDir() + "/" + key, std::ios::binary);
        if (file) {
            std::ostringstream ss;
            ss << file.rdbuf();
            return cache.emplace(key, ss.str()).first->second;
        }
        std::fprintf(stderr, "ShaderLibrary: %s not found in %s, using embedded copy\n",
                     key.c_str(), overrideDir().c_str());
    }

    for (std::size_t i = 0; i < EmbeddedShaderData::kShaderCount; ++i) {
        if (name == EmbeddedShaderData::kShaders[i].name) {
            return EmbeddedShaderData::kShaders[i].source;
        }
    }
    std::fprintf(stderr, "ShaderLibrary: unknown shader '%.*s'\n",
                 static_cast<int>(name.size()), name.data());
    return {};
}

} // namespace Render
