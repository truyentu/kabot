// Dual Frontend Compilers lowering KRL (.src/.dat + Nabot PendelWelding 1.0.3)
// and SkillFlow ("skill-flow/1.0" JSON) into unified BurstProgramIr ("burst-ir/1.0") (B21-U2).
#pragma once
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include <cstdint>
#include <string>

namespace robotcontroller::exec {
enum class CompileStatus : uint8_t {
    OK = 0, EMPTY_INPUT = 1, SYNTAX_ERROR = 2, UNRESOLVED_SYMBOL = 3, NON_FINITE_VALUE = 4,
    UNBOUNDED_LOOP = 5, ILLEGAL_ISR_RESUME = 6, UNCLOSED_ARC_OR_BLOCK = 7, UNSUPPORTED_SCHEMA = 8
};
const char* ToString(CompileStatus status) noexcept;
const char* ToString(IrBlockKind kind) noexcept;
const char* ToString(MotionPrimitiveKind kind) noexcept;

struct CompileDiagnostic { CompileStatus status = CompileStatus::OK; std::string code, message; SourceSpanPod span{}; };
struct KrlCompileInput {
    std::string program_id = "krl_main", module_name = "MAIN", dat_source, src_source;
    uint32_t default_max_loop_iterations = 0;
};
CompileStatus CompileKrlToBurstIr(const KrlCompileInput& input, BurstProgramIr& out_ir, CompileDiagnostic* out_diag = nullptr);
CompileStatus CompileSkillFlowToBurstIr(const std::string& skill_flow_json, BurstProgramIr& out_ir, CompileDiagnostic* out_diag = nullptr);
}  // namespace robotcontroller::exec
