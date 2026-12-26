// SPDX-License-Identifier: AGPL-3.0-only
#include "core/config.h"
#include "core/task.h"

#include <cstdio>
#include <stdexcept>

namespace fs::detail {

void taskFailedUnobserved(std::exception_ptr e) {
  // (what the browser prints as "Uncaught (in promise)")
  try {
    if (e) std::rethrow_exception(e);
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "%s: uncaught in a task: %s\n", PE_LOG_TAG, ex.what());
  } catch (...) {
    std::fprintf(stderr, "%s: uncaught in a task\n", PE_LOG_TAG);
  }
}

}  // namespace fs::detail
