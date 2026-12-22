#include "mf.hpp"
#include <fstream>

namespace {
std::string trim_whitespace(const std::string& s) {
    auto b = s.find_first_not_of(" \t'\""), e = s.find_last_not_of(" \t'\"\r");
    return b == std::string::npos ? "" : s.substr(b, e - b + 1);
}
}

TirFile::TirFile(const std::string& path) {
    std::ifstream in(path);
    std::string line;

    while (std::getline(in, line)) {
        // ignore comments
        if(line.starts_with("!") || line.starts_with("$")) continue;
        auto eq = line.find('=');

        // ignore headers
        if (eq == std::string::npos) continue;

        try {
            std::string key = trim_whitespace(line.substr(0, eq));
            float val = std::stof(trim_whitespace(line.substr(eq + 1)));
            table[key] = val;
        } catch (...) {
            // value was a string
        }
    }
}

float TirFile::get(const std::string& key) {
    return table[key];
}

