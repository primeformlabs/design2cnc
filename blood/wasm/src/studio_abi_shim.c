/* Zero-import ClearNC Studio WebAssembly C-ABI shim for Design2CNC Blood.
 *
 * Guarded by `#ifdef __wasm__` so native `blood test` never collides with libc `free(void*)`.
 * On `wasm32-unknown-unknown`, exports the exact 5 required Studio symbols:
 *   alloc(len), free(ptr, len), result_ptr(), result_len(), step_to_nc_eval(...)
 *
 * Uses a single reusable result buffer (starting at 256 KiB, grown on demand) so typical
 * STEP-to-ClearNC calls execute in a single pass without redundant re-evaluation.
 */
#ifdef __wasm__

#include <stddef.h>
#include <stdint.h>

extern void *blood_alloc(size_t size, size_t align);
extern void blood_free(void *ptr, size_t size);

extern int32_t d2cnc_step_to_nc_eval(
    const uint8_t *step_ptr, size_t step_len,
    const uint8_t *req_ptr, size_t req_len,
    uint8_t *out_ptr, size_t out_len
);

extern int32_t d2cnc_tessellate_step_bin(
    const uint8_t *step_ptr, size_t step_len,
    double deflection_mm,
    uint8_t *out_ptr, size_t out_len
);

static uint8_t *g_result_buf = (uint8_t *)0;
static size_t g_result_cap = 0;
static size_t g_result_len = 0;

static int ensure_result_cap(size_t min_cap) {
    if (g_result_buf != (uint8_t *)0 && g_result_cap >= min_cap) {
        return 1;
    }
    size_t target = min_cap < 262144u ? 262144u : min_cap;
    if (g_result_buf != (uint8_t *)0 && g_result_cap > 0) {
        blood_free(g_result_buf, g_result_cap);
        g_result_buf = (uint8_t *)0;
        g_result_cap = 0;
        g_result_len = 0;
    }
    uint8_t *next = (uint8_t *)blood_alloc(target, 16u);
    if (next == (uint8_t *)0) {
        return 0;
    }
    g_result_buf = next;
    g_result_cap = target;
    return 1;
}

static int json_has_ok_true(const uint8_t *buf, size_t len) {
    /* Scan for `"ok":true` (10 bytes: " o k " : t r u e) or `"ok": true`. */
    static const uint8_t needle[9] = { '"', 'o', 'k', '"', ':', 't', 'r', 'u', 'e' };
    if (len < 9u) {
        return 0;
    }
    size_t limit = len - 9u;
    for (size_t i = 0; i <= limit; ++i) {
        if (buf[i] != '"') {
            continue;
        }
        int match = 1;
        for (size_t j = 1; j < 9u; ++j) {
            if (buf[i + j] != needle[j]) {
                match = 0;
                break;
            }
        }
        if (match) {
            return 1;
        }
    }
    return 0;
}

__attribute__((export_name("alloc")))
void *studio_alloc(size_t len) {
    return blood_alloc(len > 0u ? len : 1u, 16u);
}

__attribute__((export_name("free")))
void studio_free(void *ptr, size_t len) {
    if (ptr != (void *)0) {
        blood_free(ptr, len > 0u ? len : 1u);
    }
}

__attribute__((export_name("result_ptr")))
const uint8_t *studio_result_ptr(void) {
    return g_result_buf;
}

__attribute__((export_name("result_len")))
size_t studio_result_len(void) {
    return g_result_len;
}

__attribute__((export_name("step_to_nc_eval")))
int32_t studio_step_to_nc_eval(
    const uint8_t *step_ptr, size_t step_len,
    const uint8_t *req_ptr, size_t req_len
) {
    if (!ensure_result_cap(262144u)) {
        g_result_len = 0;
        return 1;
    }
    int32_t rc = d2cnc_step_to_nc_eval(
        step_ptr, step_len,
        req_ptr, req_len,
        g_result_buf, g_result_cap
    );
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc));
        if (!ensure_result_cap(needed)) {
            g_result_len = 0;
            return 1;
        }
        rc = d2cnc_step_to_nc_eval(
            step_ptr, step_len,
            req_ptr, req_len,
            g_result_buf, g_result_cap
        );
    }
    if (rc < 0) {
        g_result_len = 0;
        return 1;
    }
    g_result_len = (size_t)rc;
    return json_has_ok_true(g_result_buf, g_result_len) ? 0 : 1;
}

__attribute__((export_name("tessellate_step_bin")))
int32_t studio_tessellate_step_bin(
    const uint8_t *step_ptr, size_t step_len,
    double deflection_mm
) {
    /* Pre-size output buffer generously for multi-megabyte STEP files so complex solids
     * tessellate in a single pass without redundant re-evaluation. */
    size_t init_cap = step_len > 2097152u ? 16777216u : 2097152u;
    if (!ensure_result_cap(init_cap)) {
        g_result_len = 0;
        return 1;
    }
    int32_t rc = d2cnc_tessellate_step_bin(
        step_ptr, step_len,
        deflection_mm,
        g_result_buf, g_result_cap
    );
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc));
        if (!ensure_result_cap(needed)) {
            g_result_len = 0;
            return 1;
        }
        rc = d2cnc_tessellate_step_bin(
            step_ptr, step_len,
            deflection_mm,
            g_result_buf, g_result_cap
        );
    }
    if (rc < 4) {
        g_result_len = rc > 0 ? (size_t)rc : 0;
        return 1;
    }
    /* Check DTES v1 magic "DTES" = 0x53455444 LE (error payloads return JSON starting with '{'). */
    g_result_len = (size_t)rc;
    if (g_result_buf[0] == 'D' && g_result_buf[1] == 'T' &&
        g_result_buf[2] == 'E' && g_result_buf[3] == 'S') {
        return 0;
    }
    return 1;
}

#endif /* __wasm__ */
