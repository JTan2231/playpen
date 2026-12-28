#pragma once

#include <cstdint>

namespace slamformer {

inline constexpr char magic[8] = {'S', 'F', '1', '1', 'L', '0', '0', '2'};

// Little endian. The directory immediately follows the header.
struct Header {
    char magic[8];
    std::uint32_t count;
    char reserved[244];
};

struct Record {
    char name[112];
    std::uint64_t offset;   // Bytes from the start of the file, aligned to 256.
    std::uint64_t elements; // Half values, including padding within the tensor.
};

static_assert(sizeof(Header) == 256 && sizeof(Record) == 128);

} // namespace slamformer
