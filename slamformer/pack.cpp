// Offline packer for Jarrome/SLAM-Former 224/V1.1-long.pth only.
// The Make target pins the digest. Read the raw FP32 storages without
// interpreting or executing the checkpoint's Python pickle.
#include "format.hpp"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace slamformer;
using std::string;
using std::to_string;

enum Layout { flat, matrix, patch, confidence, conv, transposeConv };

struct Tensor {
    string name;
    int out, in = 1, taps = 1;
    Layout layout = flat;
    std::streamoff source = 0;
    int size() const { return out * in * taps; }
};

// Each contiguous tensor owns one storage. The storage number is its
// position in this specific state dict.
std::vector<Tensor> tensors() {
    std::vector<Tensor> list = {
        {"register_token", 5*1024}, {"image_mean", 3}, {"image_std", 3},
        {"encoder.cls_token", 1024}, {"encoder.pos_embed", 1370*1024},
        {"encoder.register_tokens", 4*1024},
        {"encoder.patch_embed.proj.weight", 1024, 588, 1, patch},
        {"encoder.patch_embed.proj.bias", 1024}
    };
    auto layer = [&](const string& name, int out, int in = 1, Layout layout = matrix, int taps = 1) {
        if (in == 1) layout = flat;
        list.push_back({name+".weight", out, in, taps, layout});
        list.push_back({name+".bias", out, 1, 1, layout == confidence ? confidence : flat});
    };
    auto blocks = [&](const string& prefix, int depth, bool scale, bool qkNorm) {
        for (int i = 0; i < depth; ++i) {
            string p = prefix+to_string(i)+".";
            layer(p+"norm1", 1024);
            layer(p+"attn.qkv", 3072, 1024);
            layer(p+"attn.proj", 1024, 1024);
            if (qkNorm) {
                layer(p+"attn.q_norm", 64);
                layer(p+"attn.k_norm", 64);
            }
            if (scale) list.push_back({p+"ls1.gamma", 1024});
            layer(p+"norm2", 1024);
            layer(p+"mlp.fc1", 4096, 1024);
            layer(p+"mlp.fc2", 1024, 4096);
            if (scale) list.push_back({p+"ls2.gamma", 1024});
        }
    };
    auto decoder = [&](const string& name, int out) {
        layer(name+".projects", 1024, 2048);
        blocks(name+".blocks.", 5, false, false);
        layer(name+".linear_out", out, 1024);
    };

    blocks("encoder.blocks.", 24, true, false);
    layer("encoder.norm", 1024);
    blocks("decoder.", 36, true, true);
    decoder("point_decoder", 1024);
    int in = 1024;
    for (int i = 0; i < 3; ++i) {
        const string p = "point_head.upsample_blocks."+to_string(i)+".";
        const int c = 256 >> i;
        layer(p+"0.0", c, in+2, transposeConv, 4);
        layer(p+"0.1", c, c, conv, 9);
        for (int j = 1; j <= 2; ++j) {
            const string r = p+to_string(j)+".layers.";
            layer(r+"0", c);
            layer(r+"2", 2*c, c, conv, 9);
            layer(r+"3", 2*c);
            layer(r+"5", c, 2*c, conv, 9);
        }
        in = c;
    }
    for (int i = 0; i < 2; ++i) {
        const string p = "point_head.output_block."+to_string(i)+".";
        layer(p+"0", 32, 66, conv, 9);
        layer(p+"2", 2-i, 32, conv);
    }
    decoder("conf_decoder", 1024);
    layer("conf_head.proj", 196, 1024, confidence);
    decoder("camera_decoder", 512);
    for (int i = 0; i < 2; ++i)
        for (int j = 1; j <= 3; ++j)
            layer("camera_head.res_conv."+to_string(i)+".res_conv"+to_string(j), 512, 512);
    layer("camera_head.more_mlps.0", 512, 512, flat);
    layer("camera_head.more_mlps.2", 512, 512, flat);
    layer("camera_head.fc_t", 3, 512, flat);
    layer("camera_head.fc_rot", 9, 512, flat);
    return list;
}

void locate(std::ifstream& input, std::vector<Tensor>& list) {
    if (input.tellg() != 3865823438LL)
        throw std::runtime_error("expected the original V1.1-long.pth");
    input.seekg(270870); // First ZIP storage after data.pkl and byteorder.
    const string prefix = "checkpoint-final/data/";
    for (size_t i = 0; i < list.size(); ++i) {
        std::uint16_t h[15];
        input.read(reinterpret_cast<char*>(h), sizeof(h));
        string name(h[13], '\0');
        input.read(name.data(), name.size());
        if (h[0] != 0x4b50 || h[1] != 0x0403 || h[4] || name.compare(0, prefix.size(), prefix))
            throw std::runtime_error("invalid storage entry");
        auto& t = list.at(std::stoul(name.substr(prefix.size())));
        if (t.source) throw std::runtime_error("duplicate storage for "+t.name);
        input.seekg(h[14], std::ios::cur);
        t.source = input.tellg();
        const std::uint32_t bytes = t.size()*sizeof(float);
        input.seekg(bytes, std::ios::cur);
        std::uint32_t descriptor[4];
        input.read(reinterpret_cast<char*>(descriptor), sizeof(descriptor));
        if (descriptor[0] != 0x08074b50 || descriptor[2] != bytes || descriptor[3] != bytes)
            throw std::runtime_error("unexpected storage size for "+t.name);
    }
}

void convert(const Tensor& t, const float* src, std::vector<_Float16>& dst) {
    dst.resize(t.size());
    if (t.layout == conv || t.layout == transposeConv) {
        // HWIO for the NHWC convolution kernels. Transposed convolution
        // starts as IOHW, ordinary convolution starts as OIHW.
        for (int k = 0; k < t.taps; ++k)
            for (int i = 0; i < t.in; ++i)
                for (int j = 0; j < t.out; ++j) {
                    int pair = t.layout == conv ? j*t.in+i : i*t.out+j;
                    dst[(k*t.in+i)*t.out+j] = src[pair*t.taps+k];
                }
    } else if (t.layout == matrix || t.layout == patch || (t.layout == confidence && t.in>1)) {
        // Store W transposed in 8x32 tiles. Each SIMD lane reads its
        // four adjacent pairs for the four 8x8 fragments in one load.
        const int in = t.layout == patch ? 592 : t.in;
        const int out = t.layout == confidence ? 224 : t.out;
        dst.resize(in*out);
        auto* p = dst.data();
        for (int j=0; j<out; j+=32)
            for (int i=0; i<in; i+=8)
                for (int lane=0; lane<32; ++lane) {
                    int k = i + ((lane>>1)&3) + ((lane>>2)&4);
                    int col = j + ((lane&1)<<1) + ((lane>>1)&4);
                    for (int f=0; f<4; ++f)
                        for (int c=col+8*f; c<col+8*f+2; ++c)
                            *p++ = k<t.in && c<t.out ? src[c*t.in+k] : 0.f;
                }
    } else {
        std::copy_n(src, t.size(), dst.data());
        if (t.layout == confidence) dst.resize(224*t.in, 0);
    }
}

void align(std::ofstream& out, size_t n) {
    static const char zeros[16384] = {};
    out.write(zeros, (n - size_t(out.tellp())%n)%n);
}
} // namespace

int main(int argc, char** argv) try {
    if (argc != 3) throw std::runtime_error("usage: pack V1.1-long.pth weights.bin");
    std::ifstream input(argv[1], std::ios::binary | std::ios::ate);
    input.exceptions(std::ios::badbit | std::ios::failbit);
    auto list = tensors();
    locate(input, list);

    std::ofstream output(argv[2], std::ios::binary);
    output.exceptions(std::ios::badbit | std::ios::failbit);
    slamformer::Header header{};
    std::memcpy(header.magic, slamformer::magic, sizeof(header.magic));
    header.count = list.size();
    std::vector<slamformer::Record> records(header.count);
    output.seekp(sizeof(header) + records.size()*sizeof(records[0]));
    std::vector<float> src;
    std::vector<_Float16> dst;
    for (size_t i = 0; i < list.size(); ++i) {
        const auto& t = list[i];
        src.resize(t.size());
        input.seekg(t.source);
        input.read(reinterpret_cast<char*>(src.data()), src.size()*sizeof(float));
        convert(t, src.data(), dst);

        auto& r = records[i];
        align(output, 256);
        t.name.copy(r.name, sizeof(r.name)-1);
        r.offset = output.tellp();
        r.elements = dst.size();
        output.write(reinterpret_cast<const char*>(dst.data()), dst.size()*sizeof(_Float16));
    }
    align(output, 16384);
    output.seekp(0);
    output.write(reinterpret_cast<const char*>(&header), sizeof(header));
    output.write(reinterpret_cast<const char*>(records.data()), records.size()*sizeof(records[0]));
    output.close();
} catch (const std::exception& error) {
    std::cerr << "pack: " << error.what() << '\n';
    return 1;
}
