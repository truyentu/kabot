#pragma once

#include <cstdlib>
#if !defined(RUCKIG_NO_EXCEPTIONS) && (defined(__cpp_exceptions) || defined(_CPPUNWIND))
#include <exception>
#include <stdexcept>
#include <string>
#endif

#if !defined(RUCKIG_THROW)
#if defined(RUCKIG_NO_EXCEPTIONS) || (!defined(__cpp_exceptions) && !defined(_CPPUNWIND))
#define RUCKIG_THROW(msg_expr) std::abort()
#else
#define RUCKIG_THROW(msg_expr) throw ::ruckig::RuckigError(msg_expr)
#endif
#endif

namespace ruckig {

#if !defined(RUCKIG_NO_EXCEPTIONS) && (defined(__cpp_exceptions) || defined(_CPPUNWIND))
//! The base class for all exceptions
struct RuckigError: public std::runtime_error {
    explicit RuckigError(const std::string& message): std::runtime_error("\n[ruckig] " + message) { }
};
#endif

}
