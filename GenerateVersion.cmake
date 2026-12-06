# Run via `cmake -P` as a pre-build step (see CMakeLists.txt) so the
# timestamp reflects the actual build time, not just the last `cmake`
# configure — a plain `cmake --build` alone wouldn't otherwise refresh it.
string(TIMESTAMP FW_EPOCH "%s" UTC)
string(TIMESTAMP FW_STR_FALLBACK "%Y-%m-%d %H:%M" UTC)

# Prefer a git-describe-based version string — ties what's shown on the
# device to the same name a stable commit gets tagged with (see workflow:
# commits only happen once a day's work is stable/tested, tagged like
# "v0.1.0"). `git describe --tags --always --dirty` gives:
#   - "v0.1.0"                   exactly on a tagged commit
#   - "v0.1.0-3-gabc1234"        3 commits past the last tag
#   - "v0.1.0-3-gabc1234-dirty"  same, plus uncommitted changes — the
#                                normal case day-to-day, since commits are
#                                deliberately withheld until stable
#   - "abc1234[-dirty]"          no tags yet at all (--always fallback)
# Falls back to the UTC build timestamp when there's no git repo, no
# commits yet, or git itself isn't available (e.g. building from a
# source-only export) — version_str always needs *some* value.
find_package(Git QUIET)
set(FW_STR "${FW_STR_FALLBACK}")
set(FW_DIRTY FALSE)
if(GIT_EXECUTABLE)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" describe --tags --always --dirty
        WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
        OUTPUT_VARIABLE GIT_DESCRIBE_OUT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE GIT_DESCRIBE_RESULT
        ERROR_QUIET
    )
    if(GIT_DESCRIBE_RESULT EQUAL 0 AND NOT GIT_DESCRIBE_OUT STREQUAL "")
        set(FW_STR "${GIT_DESCRIBE_OUT}")
        string(FIND "${FW_STR}" "-dirty" FW_DIRTY_POS)
        if(NOT FW_DIRTY_POS EQUAL -1)
            set(FW_DIRTY TRUE)
        endif()
    endif()
endif()

# version_str is a fixed char[24] — magic(4) + version_epoch(4) +
# version_str(24) is a byte layout the client-side JS UF2 parser in
# index.html hardcodes (see X_VARIO.c's firmware_info_t) — so truncate
# defensively. A long run of commits since the last tag plus "-dirty"
# can otherwise exceed this.
set(FW_STR_MAX_LEN 23)

if(FW_DIRTY)
    # A dirty tree means no new commit since the last tag/hash, so
    # git-describe alone gives the exact same string for every build made
    # in between — multiple test builds during a day's work (the normal
    # case, since commits are deliberately withheld until stable) would
    # otherwise be indistinguishable on the device. Replace git's own
    # "-dirty" suffix with a "b" (build) marker plus a short build-time
    # suffix (HHMMSS UTC) instead, so each build still gets its own label
    # without needing a commit per build — e.g. "v0.1.2b191548". Truncate
    # the describe output (after stripping "-dirty") FIRST to leave room
    # for the suffix — truncating after appending could cut the very
    # thing meant to make it unique.
    string(REGEX REPLACE "-dirty$" "" FW_STR "${FW_STR}")
    string(TIMESTAMP FW_BUILD_TIME "%H%M%S" UTC)
    set(FW_SUFFIX "b${FW_BUILD_TIME}") # 7 chars
    math(EXPR FW_BASE_MAX_LEN "${FW_STR_MAX_LEN} - 7")
    string(LENGTH "${FW_STR}" FW_STR_LEN)
    if(FW_STR_LEN GREATER FW_BASE_MAX_LEN)
        string(SUBSTRING "${FW_STR}" 0 ${FW_BASE_MAX_LEN} FW_STR)
    endif()
    set(FW_STR "${FW_STR}${FW_SUFFIX}")
else()
    string(LENGTH "${FW_STR}" FW_STR_LEN)
    if(FW_STR_LEN GREATER FW_STR_MAX_LEN)
        string(SUBSTRING "${FW_STR}" 0 ${FW_STR_MAX_LEN} FW_STR)
    endif()
endif()

file(WRITE "${OUT}" "\
// Auto-generated on every build by GenerateVersion.cmake — do not edit.
#pragma once
#define FIRMWARE_VERSION_EPOCH  ${FW_EPOCH}u
#define FIRMWARE_VERSION_STRING \"${FW_STR}\"
")
