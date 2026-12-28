#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace slamformer {

// SLAM-Former V1.1-long, batch size one, 16 x 12 patches per image.
inline constexpr unsigned width = 224, height = 168, pixels = width*height;

struct Prediction {
    std::array<float, 16> camera_pose; // Camera to world, row major, model scale.
    // Top-to-bottom scanlines. XYZ triples and raw confidence logits, respectively.
    // Empty when requesting only poses.
    std::vector<float> local_points, points, confidence;
};

class Model {
public:
    // Load weights.bin from the packer. Each model holds one sequence.
    // Full KV and refinement history use about 14–15 MiB per frame of capacity.
    explicit Model(const char* weights, unsigned capacity = 64);
    ~Model();

    // Packed RGB8 frames. All frames in one call attend to each other and the
    // cached past. For streaming, submit the first pair together, then singles.
    // Returns one prediction per input. Throws before exceeding capacity.
    std::vector<Prediction> forward(const std::uint8_t* rgb, unsigned count = 1,
                                    bool poses_only = false);

    // Re-decode the stored frontend features jointly, replacing the KV cache.
    // Returns new predictions for every frame since reset().
    std::vector<Prediction> refine(bool poses_only = false);
    void reset() noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace slamformer
