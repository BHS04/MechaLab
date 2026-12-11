// MechaLab-maintained tridi-step helper entry point.
// The original tessellation protocol remains available for geometry-only
// callers. --xcaf emits definition-local meshes plus source occurrence data.

#include <sys/prctl.h>
#include <unistd.h>

#include <csignal>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

using IdsFn = int (*)(void *, const uint64_t *, size_t);
using PartFn = int (*)(void *, uint64_t, const float *, size_t);
using ByteWriter = int (*)(void *, const void *, size_t);

extern "C" int tridi_step_tessellate(
    const char *path, int coarse, const uint64_t *only, size_t n_only,
    void *ctx, IdsFn ids, PartFn part);
extern "C" int tridi_step_xcaf_bundle(
    const char *path, const char *source_sha256, void *ctx, ByteWriter writer);
extern "C" int tridi_step_write_xcaf_test_fixture(const char *path, double meters_per_unit);

namespace {

constexpr int USAGE = 64;
constexpr int WRITE = 3;

std::mutex output_mutex;
std::FILE *wire = nullptr;

bool put(const void *data, size_t length) {
    return std::fwrite(data, 1, length, wire) == length;
}

int on_ids(void *, const uint64_t *ids, size_t count) {
    std::lock_guard<std::mutex> lock(output_mutex);
    const auto narrowed = static_cast<uint32_t>(count);
    bool ok = put(&narrowed, sizeof(narrowed))
        && (count == 0 || put(ids, count * sizeof(uint64_t)));
    return ok ? 0 : 1;
}

int on_part(void *, uint64_t id, const float *values, size_t count) {
    std::lock_guard<std::mutex> lock(output_mutex);
    const auto byte_count = static_cast<uint32_t>(count * sizeof(float));
    bool ok = put(&id, sizeof(id))
        && put(&byte_count, sizeof(byte_count))
        && (count == 0 || put(values, static_cast<size_t>(byte_count)));
    return ok ? 0 : 1;
}

int on_bytes(void *, const void *data, size_t length) {
    std::lock_guard<std::mutex> lock(output_mutex);
    return put(data, length) ? 0 : 1;
}

bool parse_ids(const char *text, std::vector<uint64_t> &ids) {
    while (*text != '\0') {
        char *end = nullptr;
        const uint64_t id = std::strtoull(text, &end, 10);
        if (end == text || (*end != ',' && *end != '\0')) {
            return false;
        }
        ids.push_back(id);
        text = *end == ',' ? end + 1 : end;
    }
    return true;
}

bool valid_sha256(const char *value) {
    if (value == nullptr || std::strlen(value) != 64) {
        return false;
    }
    for (const char *p = value; *p != '\0'; ++p) {
        if (!((*p >= '0' && *p <= '9')
            || (*p >= 'a' && *p <= 'f')
            || (*p >= 'A' && *p <= 'F'))) {
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char **argv) {
    if ((argc == 3 || argc == 4)
        && std::strcmp(argv[1], "--write-xcaf-test-fixture") == 0) {
        double meters_per_unit = 0.001;
        if (argc == 4) {
            char *end = nullptr;
            meters_per_unit = std::strtod(argv[3], &end);
            if (end == argv[3] || *end != '\0' || !std::isfinite(meters_per_unit)
                || meters_per_unit <= 0.0) {
                std::fputs("tridi-step-helper: invalid fixture unit scale\n", stderr);
                return USAGE;
            }
        }
        prctl(PR_SET_PDEATHSIG, SIGKILL);
        return tridi_step_write_xcaf_test_fixture(argv[2], meters_per_unit);
    }
    if (argc < 2) {
        std::fputs(
            "usage: tridi-step-helper PATH [--coarse] [--only ID,...] "
            "| PATH --xcaf SOURCE_SHA256 | --write-xcaf-test-fixture PATH [METERS_PER_UNIT]\n",
            stderr);
        return USAGE;
    }

    prctl(PR_SET_PDEATHSIG, SIGKILL);

    bool xcaf = false;
    std::string source_sha256;
    int coarse = 0;
    std::vector<uint64_t> only;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--xcaf") == 0 && i + 1 < argc && !xcaf) {
            xcaf = true;
            source_sha256 = argv[++i];
            if (!valid_sha256(source_sha256.c_str()) || i + 1 != argc) {
                std::fprintf(stderr, "tridi-step-helper: invalid --xcaf arguments\n");
                return USAGE;
            }
        } else if (!xcaf && std::strcmp(argv[i], "--coarse") == 0) {
            coarse = 1;
        } else if (!xcaf && std::strcmp(argv[i], "--only") == 0
                   && i + 1 < argc && parse_ids(argv[i + 1], only)) {
            ++i;
        } else {
            std::fprintf(stderr, "tridi-step-helper: bad argument %s\n", argv[i]);
            return USAGE;
        }
    }

    const int fd = dup(STDOUT_FILENO);
    if (fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0
        || (wire = fdopen(fd, "wb")) == nullptr) {
        std::perror("tridi-step-helper: stdout");
        return WRITE;
    }
    std::setvbuf(wire, nullptr, _IONBF, 0);

    if (xcaf) {
        return tridi_step_xcaf_bundle(argv[1], source_sha256.c_str(), nullptr, on_bytes);
    }
    return tridi_step_tessellate(
        argv[1], coarse, only.data(), only.size(), nullptr, on_ids, on_part);
}
