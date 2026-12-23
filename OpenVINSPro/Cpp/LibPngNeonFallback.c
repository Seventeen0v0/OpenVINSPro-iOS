// Fallback C implementations for OpenCV 4.10's bundled libpng ARM64 NEON hooks.
// When cross-compiling OpenCV for iOS arm64 without CMAKE_SYSTEM_PROCESSOR=aarch64,
// pngpriv.h enables PNG_ARM_NEON_OPT while libpng's CMake skips arm/*.c.
// Returning 0 / no-op makes libpng cleanly execute its exact standard C paths.

void png_init_filter_functions_neon(void *png_ptr, unsigned int bpp) {
  (void)png_ptr;
  (void)bpp;
}

void png_riffle_palette_neon(void *png_ptr) {
  (void)png_ptr;
}

int png_do_expand_palette_rgba8_neon(void *png_ptr,
                                     void *row_info,
                                     const unsigned char *row,
                                     const unsigned char **ssp,
                                     unsigned char **ddp) {
  (void)png_ptr;
  (void)row_info;
  (void)row;
  (void)ssp;
  (void)ddp;
  return 0;
}

int png_do_expand_palette_rgb8_neon(void *png_ptr,
                                    void *row_info,
                                    const unsigned char *row,
                                    const unsigned char **ssp,
                                    unsigned char **ddp) {
  (void)png_ptr;
  (void)row_info;
  (void)row;
  (void)ssp;
  (void)ddp;
  return 0;
}
