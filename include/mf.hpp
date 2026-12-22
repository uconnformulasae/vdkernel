#pragma once
#include <unordered_map>
#include <string>

class TirFile {
    std::unordered_map<std::string, float> table;

public:
    explicit TirFile(const std::string& path);
    float get(const std::string& key);
};

class MagicFormula {
    TirFile tir;
public:
    
};