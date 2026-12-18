#define EIGEN_NO_MALLOC
#include "robotcore/safety/SafetyShield.hpp"
#include "safety/SafetyShieldV2Internal.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcore::safety {
namespace {
using Matrix6=Eigen::Matrix<double,6,6>;
using Matrix4=Eigen::Matrix4d;
using Vector3=Eigen::Vector3d;
constexpr double PI=3.14159265358979323846;
bool finite(double v) noexcept { return std::isfinite(v); }
double ulp(double v) noexcept {
    const double magnitude=std::abs(v);
    return std::max(magnitude-std::nextafter(magnitude,0.0),
                    std::numeric_limits<double>::denorm_min());
}
bool reconstructedVelocityValid(double previous,double position,double velocity,
                                double applied,double dt,double configuredScale) noexcept {
    const double error=std::abs(applied-velocity);
    const double budget=8.0*((ulp(previous)+ulp(position)+ulp(velocity*dt))/dt+ulp(velocity));
    const double scale=std::max(configuredScale,std::max(std::abs(velocity),std::abs(applied)));
    constexpr double RELATIVE_BUDGET=0x1p-26;
    return finite(error)&&finite(budget)&&error<=budget&&error<=RELATIVE_BUDGET*scale;
}
bool geometryEnabled(const SafetyConfig& c) noexcept {
    return c.check_cartesian||c.check_singularity||c.check_process;
}
bool validGeometryBounds(const SafetyConfig& c) noexcept {
    for(int i=0;i<3;++i) if(!finite(c.tcp_xyz_mm[i])||!finite(c.tcp_rpy_rad[i])) return false;
    if(c.check_cartesian) {
        const double lo[]={c.workspace_x_min,c.workspace_y_min,c.workspace_z_min};
        const double hi[]={c.workspace_x_max,c.workspace_y_max,c.workspace_z_max};
        for(int i=0;i<3;++i) if(!finite(lo[i])||!finite(hi[i])||lo[i]>hi[i]) return false;
    }
    if(c.check_singularity&&(!finite(c.sigma_min_threshold)||c.sigma_min_threshold<=0||
       !finite(c.jacobian_linear_scale_mm)||c.jacobian_linear_scale_mm<=0)) return false;
    if(c.check_process) {
        if(!finite(c.torch_angle_max_deg)||c.torch_angle_max_deg<0||c.torch_angle_max_deg>180||
           !finite(c.travel_speed_max_mm_s)||c.travel_speed_max_mm_s<=0||
           !finite(c.wire_feed_max_mm_min)||c.wire_feed_max_mm_min<=0) return false;
        double norm=0;
        for(double v:c.work_normal) { if(!finite(v)) return false; norm+=v*v; }
        if(!finite(norm)||std::abs(norm-1.0)>1e-6) return false;
    }
    return true;
}
bool validConfig(const SafetyConfig& c,const SafetyKinematicsModelPod& m) noexcept {
    if(m.enabled>1u||c.num_joints<1||c.num_joints>MAX_JOINTS||
       c.num_external_axes<0||c.num_external_axes>MAX_EXTERNAL_AXES||
       c.cycle_ns==0||c.cycle_ns>1000000000||
       c.stale_command_ns==0||c.stale_feedback_ns==0||
       static_cast<uint8_t>(c.strictness)>2) return false;
    for(uint8_t b:m.reserved) if(b!=0u) return false;
    if(m.enabled==0u) {
        if(c.num_external_axes>0&&c.num_joints!=MAX_ROBOT_JOINTS+c.num_external_axes) return false;
    } else {
        const int tm=static_cast<int>(m.task_mask);
        if(c.num_joints<kinematics::NDOF_MIN_ARM_JOINTS||!kinematics::IsValidUrdfChain11(m.chain11)||
           m.arm_dof!=m.chain11.arm_dof||m.ext_dof!=m.chain11.ext_dof||
           static_cast<int>(m.ext_dof)!=c.num_external_axes||
           static_cast<int>(m.arm_dof)+static_cast<int>(m.ext_dof)!=c.num_joints||
           tm<3||tm>6) return false;
        for(int i=0;i<MAX_JOINTS;++i) {
            const auto u=static_cast<std::size_t>(i);
            if(static_cast<uint8_t>(m.joint_kinds[u])>1u) return false;
            if(i<c.num_joints&&m.joint_kinds[u]!=m.chain11.joints[u].kind) return false;
        }
    }
    for(int i=0;i<c.num_joints;++i) {
        if(!finite(c.q_min[i])||!finite(c.q_max[i])||c.q_min[i]>c.q_max[i]||
           !finite(c.qd_max[i])||c.qd_max[i]<=0||
           !finite(c.qdd_max[i])||c.qdd_max[i]<=0) return false;
    }
    for(int i=c.num_joints;i<MAX_JOINTS;++i) {
        if(!finite(c.q_min[i])||!finite(c.q_max[i])||
           !finite(c.qd_max[i])||!finite(c.qdd_max[i])) return false;
    }
    if(!geometryEnabled(c)) return true;
    if(!c.kinematics_configured) return false;
    if(m.enabled==0u) {
        if(c.num_joints!=MAX_ROBOT_JOINTS+c.num_external_axes) return false;
        for(const auto& d:c.dh) {
            if(!finite(d.a_mm)||!finite(d.alpha_rad)||!finite(d.d_mm)||
               !finite(d.theta_offset_rad)||(d.sign!=1.0&&d.sign!=-1.0)) return false;
        }
    }
    return validGeometryBounds(c);
}
bool fk(const SafetyConfig& c,const std::array<double,MAX_JOINTS>& q,
        Matrix4& tcp,Matrix6* jac) noexcept {
    Matrix4 transform=Matrix4::Identity();
    std::array<Vector3,6> origins,axes;
    for(int i=0;i<6;++i) {
        origins[i]=transform.block<3,1>(0,3);
        axes[i]=transform.block<3,1>(0,2)*c.dh[i].sign;
        const auto& d=c.dh[i];
        const double theta=q[i]*d.sign+d.theta_offset_rad;
        if(!finite(theta)) return false;
        const double ct=std::cos(theta),st=std::sin(theta);
        const double ca=std::cos(d.alpha_rad),sa=std::sin(d.alpha_rad);
        Matrix4 link;
        link << ct,-st*ca,st*sa,d.a_mm*ct,
                st,ct*ca,-ct*sa,d.a_mm*st,
                0,sa,ca,d.d_mm,
                0,0,0,1;
        transform=(transform*link).eval();
    }
    Matrix4 tool=Matrix4::Identity();
    tool.block<3,3>(0,0)=(Eigen::AngleAxisd(c.tcp_rpy_rad[2],Vector3::UnitZ())*
                         Eigen::AngleAxisd(c.tcp_rpy_rad[1],Vector3::UnitY())*
                         Eigen::AngleAxisd(c.tcp_rpy_rad[0],Vector3::UnitX())).toRotationMatrix();
    tool.block<3,1>(0,3)=Vector3(c.tcp_xyz_mm[0],c.tcp_xyz_mm[1],c.tcp_xyz_mm[2]);
    tcp=(transform*tool).eval();
    if(!tcp.allFinite()) return false;
    if(jac) {
        const Vector3 tip=tcp.block<3,1>(0,3);
        for(int i=0;i<6;++i) {
            jac->block<3,1>(0,i)=axes[i].cross(tip-origins[i])/c.jacobian_linear_scale_mm;
            jac->block<3,1>(3,i)=axes[i];
        }
        if(!jac->allFinite()) return false;
    }
    return true;
}
bool evalNdofWorldTcp(const SafetyConfig& c,const kinematics::UrdfChain11Pod& ch,
                      const std::array<double,MAX_JOINTS>& q,kinematics::FkTransform& out_w) noexcept {
    if(ch.ext_track_count>0u) {
        kinematics::FkTransform wp{}; kinematics::NdofJacobian6x11 jr{};
        return kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
            ch,q,c.tcp_xyz_mm,c.tcp_rpy_rad,wp,jr,&out_w)==kinematics::NdofStatus::OK;
    }
    return kinematics::ComputeNdofArmFk(ch,q,c.tcp_xyz_mm,c.tcp_rpy_rad,out_w)==kinematics::NdofStatus::OK;
}
}

SafetyKinematicsModelPod BuildSafetyKinematicsModel(const kinematics::UrdfChain11Pod& chain) noexcept {
    SafetyKinematicsModelPod m{};
    m.arm_dof=chain.arm_dof; m.ext_dof=chain.ext_dof; m.task_mask=chain.task_mask;
    m.enabled=chain.configured; m.chain11=chain;
    const int tot=std::min(MAX_JOINTS,static_cast<int>(chain.arm_dof)+static_cast<int>(chain.ext_dof));
    for(int i=0;i<tot&&i<MAX_JOINTS;++i) {
        if(i>=0) m.joint_kinds[static_cast<std::size_t>(i)]=chain.joints[static_cast<std::size_t>(i)].kind;
    }
    return m;
}

SafetyShield::SafetyShield(const SafetyConfig& c) noexcept : config_(c) {}
SafetyShield::SafetyShield(const SafetyConfig& c,const SafetyKinematicsModelPod& m) noexcept
    : config_(c),model_(m) {}
void SafetyShield::UpdateConfig(const SafetyConfig& c) noexcept { config_=c; }
void SafetyShield::UpdateKinematicsModel(const SafetyKinematicsModelPod& m) noexcept { model_=m; }
bool SafetyShield::UpdateDynamicLimits(const SafetyDynamicLimitsPod& l) noexcept {
    return detail::StoreDynamicLimits(config_,l,v2_ext_storage_);
}
bool SafetyShield::UpdateWorkspaceZones(const WorkspaceZoneSetPod& z) noexcept {
    return detail::StoreWorkspaceZones(config_,model_,z,v2_ext_storage_);
}
bool SafetyShield::UpdateV2Policy(const SafetyV2PolicyPod& p) noexcept {
    return detail::StoreV2Policy(p,v2_ext_storage_);
}
const SafetyConfig& SafetyShield::GetConfig() const noexcept { return config_; }
const SafetyKinematicsModelPod& SafetyShield::GetKinematicsModel() const noexcept { return model_; }
SafetyV2PolicyPod SafetyShield::GetV2Policy() const noexcept {
    return detail::LoadV2Header(v2_ext_storage_).policy;
}

SafetyVerdict SafetyShield::Verify(const SafetyInput& s) const noexcept {
    SafetyInputV2 v2{};
    v2.base=s;
    return Verify(v2,nullptr);
}

SafetyVerdict SafetyShield::Verify(const SafetyInputV2& in,SafetyV2DiagnosticsPod* out_diag) const noexcept {
    const SafetyInput& s=in.base;
    SafetyVerdict result;
    result.timestamp_ns=s.timestamp_ns;
    SafetyV2DiagnosticsPod diag{};
    const auto finish=[&](const SafetyVerdict& v) noexcept {
        if(out_diag!=nullptr) *out_diag=diag;
        return v;
    };
    const auto reject=[&](ViolationCode code,SafetyV2Reason reason=SafetyV2Reason::NONE) noexcept {
        result.verdict=Verdict::REJECT; result.primary_violation=code;
        result.clamped_q.fill(0); result.clamped_qd.fill(0);
        diag.clamped_qdd.fill(0);
        diag.reason=reason;
        if(reason==SafetyV2Reason::NONE) diag.worst_joint_index=-1;
        return finish(result);
    };
    if(s.estop_active) return reject(ViolationCode::E_STOP);
    if(s.servo_fault) return reject(ViolationCode::SERVO_FAULT);
    if(s.collision_detected) return reject(ViolationCode::COLLISION);
    const auto& c=config_;
    if(!validConfig(c,model_)) return reject(ViolationCode::INVALID_CONFIG);
    const detail::SafetyShieldV2Header hdr=detail::LoadV2Header(v2_ext_storage_);
    if(!detail::IsValidV2Header(hdr))
        return reject(ViolationCode::INVALID_CONFIG,SafetyV2Reason::INVALID_V2_POLICY);
    SafetyDynamicLimitsPod dyn{};
    if(detail::HasAnyV2Enforced(hdr.policy)) {
        SafetyV2Reason cfg_reason=SafetyV2Reason::NONE;
        if(!detail::ValidateV2ConfigAndLoadDyn(c,model_,v2_ext_storage_,hdr,dyn,cfg_reason))
            return reject(ViolationCode::INVALID_CONFIG,cfg_reason);
    }
    for(int i=0;i<MAX_JOINTS;++i) {
        if(!finite(s.target_q[i])||!finite(s.target_qd[i])||
           !finite(s.current_q[i])||!finite(s.current_qd[i])) return reject(ViolationCode::INVALID_INPUT);
        if(i>=c.num_joints&&(s.target_q[i]!=0.0||s.target_qd[i]!=0.0||
           s.current_q[i]!=0.0||s.current_qd[i]!=0.0)) return reject(ViolationCode::INVALID_INPUT);
    }
    if(!finite(s.wire_feed_mm_min)) return reject(ViolationCode::INVALID_INPUT);
    {
        SafetyV2Reason in_reason=SafetyV2Reason::NONE;
        if(!detail::ValidateV2InputFields(c,in,in_reason))
            return reject(ViolationCode::INVALID_INPUT,in_reason);
    }
    if(s.last_feedback_ns>s.timestamp_ns||s.timestamp_ns-s.last_feedback_ns>c.stale_feedback_ns)
        return reject(ViolationCode::STALE_FEEDBACK);
    if(s.command_ts_ns>s.timestamp_ns||s.timestamp_ns-s.command_ts_ns>c.stale_command_ns)
        return reject(ViolationCode::STALE_COMMAND);
    if(hdr.policy.enforce_jerk!=0u&&in.has_current_qdd==0u)
        return reject(ViolationCode::INVALID_INPUT,SafetyV2Reason::MISSING_CURRENT_QDD);
    result.verdict=Verdict::ACCEPT; result.primary_violation=ViolationCode::NONE;
    const double dt=static_cast<double>(c.cycle_ns)*1e-9;
    const auto violation=[&](ViolationCode code) noexcept {
        if(result.primary_violation==ViolationCode::NONE) result.primary_violation=code;
        result.verdict=Verdict::CLAMP;
    };
    const bool v2_joint=(hdr.policy.enforce_jerk!=0u||hdr.policy.enforce_braking_envelope!=0u);
    double min_omega_margin=std::numeric_limits<double>::infinity();
    bool have_omega_margin=false;
    for(int i=0;i<c.num_joints;++i) {
        if(s.current_q[i]<c.q_min[i]||s.current_q[i]>c.q_max[i]) return reject(ViolationCode::JOINT_POS_LIMIT);
        double q=std::clamp(s.target_q[i],c.q_min[i],c.q_max[i]);
        if(s.target_q[i]<c.q_min[i]||s.target_q[i]>c.q_max[i]) violation(ViolationCode::JOINT_POS_LIMIT);
        const double wanted=(q-s.current_q[i])/dt;
        if(!finite(wanted)) return reject(ViolationCode::INVALID_INPUT);
        double low=(c.q_min[i]-s.current_q[i])/dt,high=(c.q_max[i]-s.current_q[i])/dt;
        if(c.check_velocity) {
            low=std::max(low,-c.qd_max[i]); high=std::min(high,c.qd_max[i]);
            if(std::abs(wanted)>c.qd_max[i]||std::abs(s.target_qd[i])>c.qd_max[i])
                violation(ViolationCode::JOINT_VEL_LIMIT);
        }
        if(c.check_acceleration) {
            const double accLow=s.current_qd[i]-c.qdd_max[i]*dt;
            const double accHigh=s.current_qd[i]+c.qdd_max[i]*dt;
            if(!finite(accLow)||!finite(accHigh)) return reject(ViolationCode::INVALID_INPUT);
            low=std::max(low,accLow); high=std::min(high,accHigh);
            if(wanted<accLow||wanted>accHigh) violation(ViolationCode::JOINT_ACC_LIMIT);
        }
        if(low>high) return reject(ViolationCode::JOINT_ACC_LIMIT);
        if(!v2_joint) {
            const double velocity=std::clamp(wanted,low,high);
            q=std::clamp(s.current_q[i]+velocity*dt,c.q_min[i],c.q_max[i]);
            const double appliedVelocity=(q-s.current_q[i])/dt;
            if(!finite(q)||!finite(appliedVelocity)) return reject(ViolationCode::INVALID_INPUT);
            if(!reconstructedVelocityValid(s.current_q[i],q,velocity,appliedVelocity,dt,c.qd_max[i]))
                return reject(ViolationCode::INVALID_INPUT);
            result.clamped_q[i]=q; result.clamped_qd[i]=std::clamp(appliedVelocity,low,high);
            if(out_diag!=nullptr) {
                const double a_out=(result.clamped_qd[i]-s.current_qd[i])/dt;
                diag.clamped_qdd[i]=finite(a_out)?a_out:0.0;
            }
        } else {
            double out_q=0.0,out_qd=0.0,out_qdd=0.0,j_om=0.0; bool has_j_om=false;
            const auto st=detail::FinalizeV2JointStep(
                i,c,dyn,hdr.policy,dt,s.current_q[i],s.current_qd[i],in.current_qdd[i],wanted,low,high,
                result.verdict,result.primary_violation,diag,out_q,out_qd,out_qdd,has_j_om,j_om);
            if(st==detail::V2JointStatus::REJECT_JERK)
                return reject(ViolationCode::JOINT_ACC_LIMIT,SafetyV2Reason::JERK_LIMIT);
            if(st==detail::V2JointStatus::REJECT_OMEGA)
                return reject(ViolationCode::JOINT_ACC_LIMIT,SafetyV2Reason::BRAKING_ENVELOPE);
            if(st==detail::V2JointStatus::REJECT_ACC) return reject(ViolationCode::JOINT_ACC_LIMIT);
            if(st==detail::V2JointStatus::REJECT_OVERFLOW)
                return reject(ViolationCode::INVALID_INPUT,SafetyV2Reason::NUMERICAL_OVERFLOW);
            result.clamped_q[i]=out_q; result.clamped_qd[i]=out_qd; diag.clamped_qdd[i]=out_qdd;
            if(has_j_om) { min_omega_margin=std::min(min_omega_margin,j_om); have_omega_margin=true; }
        }
    }
    if(have_omega_margin) diag.worst_stopping_margin=min_omega_margin;
    if(result.verdict==Verdict::CLAMP&&c.strictness==Strictness::HARD_REJECT)
        return reject(result.primary_violation,diag.reason);
    if(geometryEnabled(c)&&model_.enabled==0u) {
        Matrix4 target;
        Matrix6 jac;
        if(!fk(c,result.clamped_q,target,c.check_singularity?&jac:nullptr)) return reject(ViolationCode::INVALID_INPUT);
        if(c.check_cartesian) {
            const double x=target(0,3),y=target(1,3),z=target(2,3);
            if(x<c.workspace_x_min||x>c.workspace_x_max||y<c.workspace_y_min||y>c.workspace_y_max||
               z<c.workspace_z_min||z>c.workspace_z_max) return reject(ViolationCode::CARTESIAN_LIMIT);
        }
        if(c.check_singularity) {
            const Matrix6 gram=(jac*jac.transpose()).eval();
            if(!gram.allFinite()) return reject(ViolationCode::INVALID_INPUT);
            const Eigen::SelfAdjointEigenSolver<Matrix6> es(gram,Eigen::EigenvaluesOnly);
            if(es.info()!=Eigen::Success||!es.eigenvalues().allFinite()) return reject(ViolationCode::INVALID_INPUT);
            const double sigma=std::sqrt(std::max(0.0,es.eigenvalues().minCoeff()));
            if(!finite(sigma)||sigma<c.sigma_min_threshold) return reject(ViolationCode::SINGULARITY);
        }
        if(c.check_process) {
            Matrix4 current;
            if(!fk(c,s.current_q,current,nullptr)) return reject(ViolationCode::INVALID_INPUT);
            const Vector3 normal(c.work_normal[0],c.work_normal[1],c.work_normal[2]);
            const double dot=target.block<3,1>(0,2).dot(normal);
            const double angle=std::acos(std::clamp(dot,-1.0,1.0))*180.0/PI;
            const double speed=(target.block<3,1>(0,3)-current.block<3,1>(0,3)).norm()/dt;
            if(!finite(angle)||!finite(speed)||angle>c.torch_angle_max_deg||speed>c.travel_speed_max_mm_s||
               s.wire_feed_mm_min<0||s.wire_feed_mm_min>c.wire_feed_max_mm_min) return reject(ViolationCode::PROCESS_LIMIT);
        }
    } else if(geometryEnabled(c)) {
        kinematics::UrdfChain11Pod ch=model_.chain11; ch.task_mask=model_.task_mask;
        kinematics::FkTransform tgt{};
        if(!evalNdofWorldTcp(c,ch,result.clamped_q,tgt)) return reject(ViolationCode::INVALID_INPUT);
        if(c.check_cartesian) {
            const double x=tgt[3],y=tgt[7],z=tgt[11];
            if(x<c.workspace_x_min||x>c.workspace_x_max||y<c.workspace_y_min||y>c.workspace_y_max||
               z<c.workspace_z_min||z>c.workspace_z_max) return reject(ViolationCode::CARTESIAN_LIMIT);
        }
        if(c.check_singularity) {
            double sigma=0.0;
            if(kinematics::ComputeNdofHomogeneousTaskSigmaMin(
                   ch,result.clamped_q,c.tcp_xyz_mm,c.tcp_rpy_rad,c.jacobian_linear_scale_mm,sigma,nullptr)!=kinematics::NdofStatus::OK)
                return reject(ViolationCode::INVALID_INPUT);
            if(!finite(sigma)||sigma<c.sigma_min_threshold) return reject(ViolationCode::SINGULARITY);
        }
        if(c.check_process) {
            kinematics::FkTransform cur{};
            if(!evalNdofWorldTcp(c,ch,s.current_q,cur)) return reject(ViolationCode::INVALID_INPUT);
            const double dot=tgt[2]*c.work_normal[0]+tgt[6]*c.work_normal[1]+tgt[10]*c.work_normal[2];
            const double angle=std::acos(std::clamp(dot,-1.0,1.0))*180.0/PI;
            const double speed=std::hypot(tgt[3]-cur[3],std::hypot(tgt[7]-cur[7],tgt[11]-cur[11]))/dt;
            if(!finite(angle)||!finite(speed)||angle>c.torch_angle_max_deg||speed>c.travel_speed_max_mm_s||
               s.wire_feed_mm_min<0||s.wire_feed_mm_min>c.wire_feed_max_mm_min) return reject(ViolationCode::PROCESS_LIMIT);
        }
    }
    if(hdr.policy.enforce_workspace_zones!=0u) {
        ViolationCode z_viol=ViolationCode::NONE;
        if(!detail::EvaluateV2WorkspaceZones(c,model_,v2_ext_storage_,result.clamped_q,z_viol,diag))
            return reject(z_viol,diag.reason);
    }
    return finish(result);
}

const char* ToString(Verdict v) noexcept {
    switch(v) {
        case Verdict::ACCEPT:return "ACCEPT";
        case Verdict::CLAMP:return "CLAMP";
        case Verdict::REJECT:return "REJECT";
        default:return "UNKNOWN";
    }
}
const char* ToString(ViolationCode v) noexcept {
    switch(v) {
        case ViolationCode::NONE:return "NONE";
        case ViolationCode::JOINT_POS_LIMIT:return "JOINT_POS_LIMIT";
        case ViolationCode::JOINT_VEL_LIMIT:return "JOINT_VEL_LIMIT";
        case ViolationCode::JOINT_ACC_LIMIT:return "JOINT_ACC_LIMIT";
        case ViolationCode::CARTESIAN_LIMIT:return "CARTESIAN_LIMIT";
        case ViolationCode::SINGULARITY:return "SINGULARITY";
        case ViolationCode::STALE_FEEDBACK:return "STALE_FEEDBACK";
        case ViolationCode::SERVO_FAULT:return "SERVO_FAULT";
        case ViolationCode::E_STOP:return "E_STOP";
        case ViolationCode::PROCESS_LIMIT:return "PROCESS_LIMIT";
        case ViolationCode::COLLISION:return "COLLISION";
        case ViolationCode::INVALID_INPUT:return "INVALID_INPUT";
        case ViolationCode::INVALID_CONFIG:return "INVALID_CONFIG";
        case ViolationCode::STALE_COMMAND:return "STALE_COMMAND";
        case ViolationCode::INVALID_ABI:return "INVALID_ABI";
        default:return "UNKNOWN";
    }
}
}
