# openjpeg
This filter decodes JPEG2000 streams, including High Throughput JPEG 2000 (HTJ2K, Part 15: .jph, .jhc, .j2c), through OpenJPEG library.

## Depths and colours

Pictures of any depth leave with 8 bits per sample, reduced from all their bits.

- Grey, RGB and their variants with alpha leave as RGB, without the alpha.
- Luminance and differences of colour, in 4:2:0, 4:2:2 or 4:4:4, are recognised
  by the size of the components, by the `colr` box of JP2, or because the
  demultiplexer declares the pixel format `yuv`. They leave as YUV 4:2:0 for a
  video, and as RGB for a still picture.
- The XYZ colours of digital cinema (SMPTE ST 428-1) are converted to BT.709.
  They are recognised by the profile of the codestream, or by a demultiplexer
  that declares the primaries number 10.

## 16-bit grey for a DICOM demultiplexer

When the source of a bare codestream declares the pixel format
`GF_4CC('G','R','1','6')` - 16-bit grey, little endian, the stored value
right-aligned, which the `dicom` filter sets on grey frames - a
one-component picture leaves in that format with all its bits, signed
samples keeping their two's complement bits, instead of being cut to 8 bits
and replicated to RGB. The `greywin` filter then windows it. Other
pictures, and every other source, are decoded as before.

## Requirements

[CMake](https://cmake.org/) is used as a build system. To install it, follow
[Debian build instructions](developing_in_debian.md).

[Emscripten SDK](https://emscripten.org/) is required for building
WebAssembly artifacts. To install it, follow the
[Download and Install](https://emscripten.org/docs/getting_started/downloads.html)
guide:

```bash
cd $OPT

# Get the emsdk repo.
git clone https://github.com/emscripten-core/emsdk.git

# Enter that directory.
cd emsdk

# Download and install the latest SDK tools.
./emsdk install latest

# Make the "latest" SDK "active" for the current user. (writes ~/.emscripten file)
./emsdk activate latest
```

## Building the accessor

```bash
# Setup EMSDK and other environment variables. In practice EMSDK is set to be
# $OPT/emsdk.
source $OPT/emsdk/emsdk_env.sh

# Assuming you are in the root level of the cloned repo :
emcmake cmake .
emmake make
```

Once built, you can use and distribute openjpeg_1.wasm with your universal tags.

## Documentation

For more details, please visit our documentation at https://bevara.com/documentation/develop/.
