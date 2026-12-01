#pragma once

#include <string_view>

namespace irmv {

// The revision this build was made from, as `git rev-parse HEAD` reported it
// when the build tree last checked it. The value lives in a generated source of
// the build tree, so asking for it never allocates, reads a file or runs Git.
// A build from a source copy without Git metadata reports "unknown"; it never
// invents a revision.
inline constexpr std::string_view kUnknownSdkGitSha{"unknown"};

std::string_view SdkGitSha() noexcept;

// True only when the generated identity proves the source tree was clean
// (`git status --porcelain --untracked-files=no` was empty); false when it was
// dirty, and unknown when Git or the repository was unavailable.
std::string_view SdkBuildSourceDirty() noexcept;

// A single JSON object with the build revision, source cleanliness, build type,
// compiler, pinned dependency revisions and the vendor library digest. It is a
// compile-time literal; callers parse it into their own metadata. A value the
// build could not establish is the string "unknown".
std::string_view SdkBuildManifestJson() noexcept;

}  // namespace irmv
