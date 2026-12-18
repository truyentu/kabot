// SHA-256 pinned Non-RT perception model registry & canary/rollback state (M-PER / F068, F075).
#pragma once
#include "robotperception/pose_est/PlanarFilletSeamExtractor.hpp"
#include <cstdint>
#include <filesystem>
#include <string>

namespace robotperception::policy {

enum class RegistryStatus : uint8_t {
    OK = 0,
    INVALID_ARGUMENT = 1,
    HASH_MISMATCH = 2,
    UNVALIDATED_MODEL = 3,
    NOT_FOUND = 4,
    ALREADY_EXISTS = 5,
    IO_ERROR = 6,
    PARSE_ERROR = 7,
    UNSUPPORTED_VERSION = 8
};

const char* ToString(RegistryStatus status) noexcept;

struct ModelCard {
    std::string model_id = "ransac_fillet_v1";
    std::string model_version = "0.1.0";
    pose_est::PlanarFilletExtractorConfig params{};
    std::string manifest_sha256{};
    std::string validation_report_sha256{};
    bool safety_regression_passed = false;
    double holdout_rms_mm = 0.0;
    double holdout_intervention_rate = 0.0;
    std::string lane = "active";
};

std::string ComputeSha256Hex(const std::string& data);
std::string ComputeModelManifestSha256(const ModelCard& card);
bool ValidateModelCardBounds(const ModelCard& card) noexcept;

class ModelRegistry {
public:
    explicit ModelRegistry(std::filesystem::path registry_dir = {});

    RegistryStatus LoadOrInitDefault();
    RegistryStatus RegisterCanary(const ModelCard& candidate);
    RegistryStatus PromoteCanary(double max_holdout_rms_mm = 0.5, double max_intervention_rate = 0.20);
    RegistryStatus RollbackToPrevious();

    const ModelCard& ActiveModel() const noexcept { return active_; }
    bool HasCanary() const noexcept { return has_canary_; }
    const ModelCard& CanaryModel() const noexcept { return canary_; }
    bool HasPreviousActive() const noexcept { return has_previous_; }
    const ModelCard& PreviousActiveModel() const noexcept { return previous_; }
    uint64_t Revision() const noexcept { return revision_; }
    bool IsLoaded() const noexcept { return loaded_; }

    static bool IsValidSha256Hex(const std::string& hex) noexcept;

private:
    RegistryStatus PersistRevision(ModelCard next_active, bool next_has_canary, ModelCard next_canary,
                                   bool next_has_prev, ModelCard next_prev, std::string rolled_back_id);
    std::filesystem::path registry_dir_;
    ModelCard active_{};
    ModelCard canary_{};
    ModelCard previous_{};
    std::string last_rolled_back_{};
    uint64_t revision_ = 0;
    bool has_canary_ = false;
    bool has_previous_ = false;
    bool loaded_ = false;
};

}  // namespace robotperception::policy
