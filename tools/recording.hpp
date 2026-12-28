#pragma once

#include "../slamformer/model.hpp"
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>

// Replay tools run on Apple silicon, matching RGB8v1's little-endian header.
struct Recording {
    unsigned count;
    std::vector<std::uint8_t> rgb;

    explicit Recording(const char* path, const char* limit = nullptr) {
        std::ifstream file(path, std::ios::binary);
        if (!file) throw std::runtime_error(std::string("cannot open ") + path);
        char magic[8];
        std::uint32_t header[6];
        file.read(magic,sizeof magic);
        file.read(reinterpret_cast<char*>(header),sizeof header);
        if (!file || std::memcmp(magic,"RGB8v1\0",8) ||
            header[0] != slamformer::width || header[1] != slamformer::height)
            throw std::runtime_error("expected a 224x168 RGB8v1 recording");
        const auto n = limit ? std::stoul(limit) : header[2];
        if (n < 2 || n > header[2]) throw std::runtime_error("invalid frame count");
        count = n;
        const auto bytes = n*3*slamformer::pixels;
        const auto start = file.tellg();
        if (file.seekg(0,std::ios::end).tellg()-start < std::streamoff(bytes))
            throw std::runtime_error("truncated stream");
        file.seekg(start);
        rgb.resize(bytes);
        if (!file.read(reinterpret_cast<char*>(rgb.data()),bytes))
            throw std::runtime_error("failed to read camera stream");
    }

    const std::uint8_t* frame(unsigned index) const {
        return rgb.data() + std::size_t(index)*3*slamformer::pixels;
    }
};
