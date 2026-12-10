#pragma once

// Floor division (rounds toward -inf) so negative voxel/brick coords map to the
// correct brick instead of C++ truncation toward zero. Identical algorithm in
// sdf_volume.cpp (was `floor_div`) and main_window.cpp (was local `floorDiv`).
constexpr inline int floorDiv(int a, int b) {
    int q = a / b;
    int r = a % b;
    if (r != 0 && ((r < 0) != (b < 0)))
        --q;
    return q;
}
