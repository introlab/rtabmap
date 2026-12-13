// The following code is a C++ wrapper of the code presented by
// Andrew D. Wilson in "Fast Lossless Depth Image Compression" at SIGCHI'17.
// The original code is licensed under the MIT License.

#ifndef RVL_CODEC_H_
#define RVL_CODEC_H_

#include <cstddef>
#include <cstdint>
#include "rtabmap/core/rtabmap_core_export.h"

namespace rtabmap
{

class RTABMAP_CORE_EXPORT RvlCodec {
public:
    RvlCodec();
    // Compress input data into output. The size of output can be equal to (1.5 * numPixels + 4) in the worst case.
    int CompressRVL(const uint16_t * input, unsigned char * output, int numPixels);
    // Decompress input data into output. The size of output must be equal to numPixels
    // and inputSize is the number of bytes available in input. The data can come
    // from an untrusted source (e.g. a database), so decoding never reads past inputSize
    // nor writes past numPixels uint16 values, and returns false on malformed input.
    bool DecompressRVL(const unsigned char * input, size_t inputSize, uint16_t * output, int numPixels);
    // Deprecated: the input size is unknown, so a malformed input can be read past its end.
    // Use the version above with inputSize. Writes are still bounded to numPixels values.
    RTABMAP_DEPRECATED void DecompressRVL(const unsigned char * input, uint16_t * output, int numPixels);

private:
    RvlCodec(const RvlCodec &);
    RvlCodec & operator=(const RvlCodec &);

    void EncodeVLE(int value);
    // end is one past the last input word, or null if unknown (unbounded read).
    int DecodeVLE(const int * end);
    bool DecompressRVLImpl(const unsigned char * input, uint16_t * output, int numPixels, const int * end);

    int *buffer_;
    int *pBuffer_;
    int word_;
    int nibblesWritten_;
};

}  // namespace rtabmap

#endif  // RVL_CODEC_H_
