// Non-RT ipc/1.1 Group B3 (10 Nabot 1..99 Recipe/Weave CAS CRUD + FK default_weave_id + Weld DryRun/Ack)
// and Group B4 (7 Stack/ISR/IO/Role/SHA-256 Backup-Restore cmds) (ADR-008, B21-U5).
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <array>
#include <cstdint>
#include <string>

namespace robotcontroller::ipc {
enum class ControllerUserRole : uint8_t { OPERATOR = 0, EXPERT = 1, ADMIN = 2 };
const char* ToString(ControllerUserRole role) noexcept;

struct NabotRecipeSlot {
    welding::WeldRecipe recipe{};
    std::string default_weave_id;
    uint64_t saved_revision = 0;
    bool populated = false, deleted = false;
};
struct NabotWeaveSlot {
    std::string weave_id;
    int nabot_type = 0;
    welding::WeaveConfig weave{};
    uint64_t saved_revision = 0;
    bool populated = false, deleted = false;
};
class NabotWeldAndDiagIpcModule final : public IIpcCommandModule {
public:
    explicit NabotWeldAndDiagIpcModule(CellSharedContext& ctx);
    const char* ModuleName() const noexcept override { return "nabot_weld_and_diag_v11"; }
    bool TryInterceptPre(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    bool ReloadFromDisk() noexcept;
    bool ResolveBurstRecipe(const std::string& key, welding::WeldRecipe& out) noexcept;
    bool ResolveWeaveForRecipe(const std::string& key, welding::WeaveConfig& out) noexcept;
    ControllerUserRole UserRole() const noexcept { return user_role_; }
    RoleAuthStore& AuthStore() noexcept { return auth_store_; }
    const RoleAuthStore& AuthStore() const noexcept { return auth_store_; }
private:
    bool EnsureLoaded() noexcept;
    bool PersistRecipes() noexcept;
    bool PersistWeaves(bool bump_rev = true) noexcept;
    bool HasActiveWeaveId(const std::string& wid, int exclude_slot = 0) const noexcept;
    bool IsWeaveReferencedByRecipe(const std::string& wid) const noexcept;
    nlohmann::json ExportNabotSnapshot() const;
    bool ImportNabotSnapshot(const nlohmann::json& snap) noexcept;
    CellSharedContext& ctx_;
    std::array<NabotRecipeSlot, 100> recipes_{};
    std::array<NabotWeaveSlot, 100> weaves_{};
    uint64_t recipe_cat_rev_ = 0, weave_cat_rev_ = 0;
    ControllerUserRole user_role_ = ControllerUserRole::OPERATOR;
    RoleAuthStore auth_store_{};
    bool disk_loaded_ = false, catalog_corrupt_ = false;
};
}  // namespace robotcontroller::ipc
