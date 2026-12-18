#ifndef GNSS_DD_VECTOR_FACTOR_REALTIME_H_
#define GNSS_DD_VECTOR_FACTOR_REALTIME_H_

#include <Eigen/Dense>
#include <Eigen/Cholesky>
#include <Eigen/StdVector>

#include <ceres/ceres.h>

#include <gnss_comm/gnss_constant.hpp>
#include <gnss_comm/gnss_utility.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>
#include <vector>

using namespace gnss_comm;

/*
 * Phase 2H paper-consistent vector pseudorange-DD factor.
 *
 * IMPORTANT:
 * - Geometry and residual convention are inherited from the
 *   Phase-2G-corrected scalar realtime DD factor.
 * - Peer position remains a fixed, non-optimized input.
 * - Measurement covariance follows paper Eq. (18), extended to
 *   the joint shared-reference covariance required by Reviewer 3.
 * - Eq. (22) is implemented through Cholesky whitening.
 *
 * Parameter blocks:
 * [0] pose       : 7
 * [1] speed/bias : 9
 * [2] yaw        : 1
 * [3] anchor ECEF: 3
 */

struct GnssDDVectorObservation
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    int ref_sat_id;
    int target_sat_id;

    double observed_dd_m;

    Eigen::Vector3d ref_sat_pos_ecef;
    Eigen::Vector3d target_sat_pos_ecef;

    // Timestamp-associated peer position.
    // It is NOT a Ceres parameter block.
    Eigen::Vector3d peer_pos_ecef;
    // Distinct from peer GNSS pseudorange standard deviations.
    // Reported peer-position accuracy proxy [m], 0 only for legacy tests.
    double peer_pos_sigma_m;

    // Receiver-reported pseudorange standard deviations [m].
    double sigma_ref_master_m;
    double sigma_ref_peer_m;
    double sigma_target_master_m;
    double sigma_target_peer_m;

    // Existing dimensionless adaptive weight w_i.
    // Phase 2H does not redefine its internal components.
    double quality_weight;

    GnssDDVectorObservation()
        : ref_sat_id(0),
          target_sat_id(0),
          observed_dd_m(0.0),
          ref_sat_pos_ecef(Eigen::Vector3d::Zero()),
          target_sat_pos_ecef(Eigen::Vector3d::Zero()),
          peer_pos_ecef(Eigen::Vector3d::Zero()),
          peer_pos_sigma_m(0.0),
          sigma_ref_master_m(-1.0),
          sigma_ref_peer_m(-1.0),
          sigma_target_master_m(-1.0),
          sigma_target_peer_m(-1.0),
          quality_weight(1.0)
    {
    }
};

typedef std::vector<
    GnssDDVectorObservation,
    Eigen::aligned_allocator<GnssDDVectorObservation>
> GnssDDVectorObservationList;


class GnssDDVectorFactorRealtime : public ceres::CostFunction
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit GnssDDVectorFactorRealtime(
        const GnssDDVectorObservationList& observations)
        : observations_(observations),
          residual_dim_(static_cast<int>(observations.size()))
    {
        if (residual_dim_ < 1 || residual_dim_ > 5)
        {
            throw std::invalid_argument(
                "GnssDDVectorFactorRealtime requires residual dimension 1..5");
        }

        // Dynamic Ceres residual dimension, frozen parameter blocks.
        mutable_parameter_block_sizes()->push_back(7);
        mutable_parameter_block_sizes()->push_back(9);
        mutable_parameter_block_sizes()->push_back(1);
        mutable_parameter_block_sizes()->push_back(3);

        set_num_residuals(residual_dim_);

        validateObservations();
        buildMeasurementCovariance();
    }

    virtual ~GnssDDVectorFactorRealtime() {}

    virtual bool Evaluate(
        double const* const* parameters,
        double* residuals,
        double** jacobians) const override
    {
        if (parameters == nullptr || residuals == nullptr)
            return false;

        Eigen::VectorXd r_raw;

        Eigen::Matrix<double, Eigen::Dynamic, 7> J_pose_raw;
        Eigen::Matrix<double, Eigen::Dynamic, 1> J_yaw_raw;
        Eigen::Matrix<double, Eigen::Dynamic, 3> J_anchor_raw;

        const bool need_jacobian = (jacobians != nullptr);

        if (!computeRawModel(
                parameters,
                &r_raw,
                need_jacobian ? &J_pose_raw : nullptr,
                need_jacobian ? &J_yaw_raw : nullptr,
                need_jacobian ? &J_anchor_raw : nullptr))
        {
            return false;
        }

        // Eq. (22): r_w = L^{-1} r.
        const Eigen::VectorXd r_white =
            chol_lower_
                .triangularView<Eigen::Lower>()
                .solve(r_raw);

        Eigen::Map<Eigen::VectorXd>(
            residuals,
            residual_dim_) = r_white;

        if (!jacobians)
            return true;

        // Pose Jacobian: m x 7
        if (jacobians[0])
        {
            const Eigen::Matrix<double, Eigen::Dynamic, 7> J_white =
                chol_lower_
                    .triangularView<Eigen::Lower>()
                    .solve(J_pose_raw);

            Eigen::Map<
                Eigen::Matrix<
                    double,
                    Eigen::Dynamic,
                    7,
                    Eigen::RowMajor
                >
            > J_pose(
                jacobians[0],
                residual_dim_,
                7);

            J_pose = J_white;
        }

        // Speed/bias does not enter pseudorange DD geometry.
        if (jacobians[1])
        {
            std::memset(
                jacobians[1],
                0,
                sizeof(double)
                    * static_cast<size_t>(residual_dim_)
                    * 9);
        }

        // Yaw Jacobian: m x 1
        if (jacobians[2])
        {
            const Eigen::Matrix<double, Eigen::Dynamic, 1> J_white =
                chol_lower_
                    .triangularView<Eigen::Lower>()
                    .solve(J_yaw_raw);

            Eigen::Map<
                Eigen::Matrix<
                    double,
                    Eigen::Dynamic,
                    1
                >
            > J_yaw(
                jacobians[2],
                residual_dim_,
                1);

            J_yaw = J_white;
        }

        // Anchor Jacobian: m x 3.
        // Preserve the Phase-2G first-order approximation:
        // dR_ecef_enu / d(anchor) is intentionally ignored here.
        if (jacobians[3])
        {
            const Eigen::Matrix<double, Eigen::Dynamic, 3> J_white =
                chol_lower_
                    .triangularView<Eigen::Lower>()
                    .solve(J_anchor_raw);

            Eigen::Map<
                Eigen::Matrix<
                    double,
                    Eigen::Dynamic,
                    3,
                    Eigen::RowMajor
                >
            > J_anchor(
                jacobians[3],
                residual_dim_,
                3);

            J_anchor = J_white;
        }

        return true;
    }

    int residualDimension() const
    {
        return residual_dim_;
    }

    const Eigen::MatrixXd& covariance() const
    {
        return covariance_;
    }

    const Eigen::MatrixXd& choleskyLower() const
    {
        return chol_lower_;
    }

    // Phase 2H-6G G2:
    // Apply an absolute covariance inflation scale:
    //
    //   R_eff = scale^2 * R_base
    //   L_eff = scale   * L_base
    //
    // This keeps residual and Jacobian whitening consistent.
    // The setter is called only after the current-cycle BASE
    // covariance innovation statistic has been evaluated.
    bool setCovarianceScale(const double scale)
    {
        if (!std::isfinite(scale) || scale < 1.0)
            return false;

        if (!std::isfinite(covariance_scale_) ||
            covariance_scale_ <= 0.0)
        {
            return false;
        }

        const double ratio =
            scale / covariance_scale_;

        if (!std::isfinite(ratio) || ratio <= 0.0)
            return false;

        covariance_ *= ratio * ratio;
        chol_lower_ *= ratio;

        covariance_scale_ = scale;

        return covariance_.allFinite()
            && chol_lower_.allFinite();
    }

    double covarianceScale() const
    {
        return covariance_scale_;
    }

    bool getRawResiduals(
        double const* const* parameters,
        Eigen::VectorXd* r_raw) const
    {
        if (!r_raw)
            return false;

        return computeRawModel(
            parameters,
            r_raw,
            nullptr,
            nullptr,
            nullptr);
    }

private:
    void validateObservations() const
    {
        const GnssDDVectorObservation& first =
            observations_.front();

        if (first.ref_sat_id <= 0)
            throw std::invalid_argument(
                "Invalid reference satellite ID");

        if (!validSigma(first.sigma_ref_master_m) ||
            !validSigma(first.sigma_ref_peer_m))
        {
            throw std::invalid_argument(
                "Invalid shared-reference pseudorange sigma");
        }

        if (first.ref_sat_pos_ecef.norm() < 1.0e6)
            throw std::invalid_argument(
                "Invalid reference satellite ECEF position");

        std::set<int> target_ids;

        for (size_t i = 0; i < observations_.size(); ++i)
        {
            const GnssDDVectorObservation& obs =
                observations_[i];

            if (obs.ref_sat_id != first.ref_sat_id)
                throw std::invalid_argument(
                    "Vector DD group contains multiple reference satellites");

            if ((obs.ref_sat_pos_ecef
                    - first.ref_sat_pos_ecef).norm() > 1.0e-3)
            {
                throw std::invalid_argument(
                    "Reference satellite positions are inconsistent");
            }

            if (std::abs(
                    obs.sigma_ref_master_m
                    - first.sigma_ref_master_m) > 1.0e-12 ||
                std::abs(
                    obs.sigma_ref_peer_m
                    - first.sigma_ref_peer_m) > 1.0e-12)
            {
                throw std::invalid_argument(
                    "Shared-reference sigmas are inconsistent");
            }

            if (obs.target_sat_id <= 0 ||
                obs.target_sat_id == obs.ref_sat_id)
            {
                throw std::invalid_argument(
                    "Invalid target satellite ID");
            }

            if (!target_ids.insert(obs.target_sat_id).second)
                throw std::invalid_argument(
                    "Duplicate target satellite in vector DD group");

            if (obs.target_sat_pos_ecef.norm() < 1.0e6)
                throw std::invalid_argument(
                    "Invalid target satellite ECEF position");

            if (obs.peer_pos_ecef.norm() < 1.0e6 ||
                obs.peer_pos_ecef.norm() > 7.0e6)
            {
                throw std::invalid_argument(
                    "Invalid peer ECEF position");
            }

            if (!validSigma(obs.sigma_target_master_m) ||
                !validSigma(obs.sigma_target_peer_m))
            {
                throw std::invalid_argument(
                    "Invalid target pseudorange sigma");
            }

            if (!std::isfinite(obs.quality_weight) ||
                obs.quality_weight <= 0.0)
            {
                throw std::invalid_argument(
                    "Invalid DD quality weight");
            }

            if (!std::isfinite(obs.observed_dd_m))
                throw std::invalid_argument(
                    "Invalid observed DD");
        }
    }

    void buildMeasurementCovariance()
    {
        const GnssDDVectorObservation& first =
            observations_.front();

        const double v_ref =
            first.sigma_ref_master_m
                * first.sigma_ref_master_m
            +
            first.sigma_ref_peer_m
                * first.sigma_ref_peer_m;

        Eigen::VectorXd v_target(residual_dim_);
        Eigen::VectorXd inv_sqrt_weight(residual_dim_);

        for (int i = 0; i < residual_dim_; ++i)
        {
            const GnssDDVectorObservation& obs =
                observations_[static_cast<size_t>(i)];

            v_target(i) =
                obs.sigma_target_master_m
                    * obs.sigma_target_master_m
                +
                obs.sigma_target_peer_m
                    * obs.sigma_target_peer_m;

            inv_sqrt_weight(i) =
                1.0 / std::sqrt(obs.quality_weight);
        }

        // Shared-reference unscaled covariance:
        //
        // Sigma0 = diag(v_i) + v_ref * 1*1^T
        Eigen::MatrixXd sigma0 =
            Eigen::MatrixXd::Constant(
                residual_dim_,
                residual_dim_,
                v_ref);

        sigma0.diagonal() += v_target;

        // Paper Eq. (18) quality scaling:
        //
        // Sigma = Dq * Sigma0 * Dq
        // Dq(i,i) = 1 / sqrt(w_i)
        covariance_ =
            inv_sqrt_weight.asDiagonal()
            * sigma0
            * inv_sqrt_weight.asDiagonal();

        // First-order propagation of the fixed peer-position uncertainty.
        // R_aug = R_meas + J_peer Sigma_peer J_peer^T,
        // Sigma_peer = sigma_peer^2 * I_3.  Quality scaling applies only
        // to the pseudorange measurement covariance above.
        const double sigma_peer = first.peer_pos_sigma_m;
        if (!std::isfinite(sigma_peer) || sigma_peer < 0.0)
            throw std::runtime_error("Invalid peer-position sigma");

        if (sigma_peer > 0.0)
        {
            Eigen::MatrixXd J_peer(residual_dim_, 3);
            for (int i = 0; i < residual_dim_; ++i)
            {
                const auto& obs = observations_[static_cast<size_t>(i)];
                if (!std::isfinite(obs.peer_pos_sigma_m) ||
                    std::abs(obs.peer_pos_sigma_m - sigma_peer) > 1e-8 ||
                    (obs.peer_pos_ecef - first.peer_pos_ecef).norm() > 1e-3)
                {
                    throw std::runtime_error(
                        "DD vector group has inconsistent peer state/sigma");
                }
                const Eigen::Vector3d d_ref =
                    obs.ref_sat_pos_ecef - obs.peer_pos_ecef;
                const Eigen::Vector3d d_target =
                    obs.target_sat_pos_ecef - obs.peer_pos_ecef;
                if (!d_ref.allFinite() || !d_target.allFinite() ||
                    d_ref.norm() <= 1.0 || d_target.norm() <= 1.0)
                    throw std::runtime_error("Invalid peer LOS geometry");
                // A common sign reversal leaves J Sigma J^T unchanged.
                J_peer.row(i) =
                    (d_ref.normalized() - d_target.normalized()).transpose();
            }
            covariance_ +=
                (sigma_peer * sigma_peer) * (J_peer * J_peer.transpose());
        }


        // Eq. (22) numerical realization:
        //
        // Sigma = L L^T
        // Never explicitly invert Sigma.
        Eigen::LLT<Eigen::MatrixXd> llt(covariance_);

        if (llt.info() != Eigen::Success)
        {
            throw std::runtime_error(
                "DD vector covariance Cholesky decomposition failed");
        }

        chol_lower_ = llt.matrixL();

        if (!covariance_.allFinite() ||
            !chol_lower_.allFinite())
        {
            throw std::runtime_error(
                "Non-finite DD covariance or Cholesky factor");
        }
    }

    bool computeRawModel(
        double const* const* parameters,
        Eigen::VectorXd* r_raw,
        Eigen::Matrix<double, Eigen::Dynamic, 7>* J_pose_raw,
        Eigen::Matrix<double, Eigen::Dynamic, 1>* J_yaw_raw,
        Eigen::Matrix<double, Eigen::Dynamic, 3>* J_anchor_raw) const
    {
        if (!parameters ||
            !parameters[0] ||
            !parameters[1] ||
            !parameters[2] ||
            !parameters[3] ||
            !r_raw)
        {
            return false;
        }

        const Eigen::Vector3d P_main(
            parameters[0][0],
            parameters[0][1],
            parameters[0][2]);

        const double yaw_enu_local =
            parameters[2][0];

        const Eigen::Vector3d ref_ecef(
            parameters[3][0],
            parameters[3][1],
            parameters[3][2]);

        const double sin_yaw =
            std::sin(yaw_enu_local);

        const double cos_yaw =
            std::cos(yaw_enu_local);

        Eigen::Matrix3d R_enu_local;

        R_enu_local <<
            cos_yaw, -sin_yaw, 0.0,
            sin_yaw,  cos_yaw, 0.0,
            0.0,      0.0,     1.0;

        const Eigen::Matrix3d R_ecef_enu =
            ecef2rotation(ref_ecef);

        const Eigen::Matrix3d R_ecef_local =
            R_ecef_enu * R_enu_local;

        const Eigen::Vector3d P_ecef_main =
            ref_ecef
            + R_ecef_local * P_main;

        r_raw->resize(residual_dim_);

        if (J_pose_raw)
        {
            J_pose_raw->resize(
                residual_dim_,
                7);

            J_pose_raw->setZero();
        }

        if (J_yaw_raw)
        {
            J_yaw_raw->resize(
                residual_dim_,
                1);

            J_yaw_raw->setZero();
        }

        if (J_anchor_raw)
        {
            J_anchor_raw->resize(
                residual_dim_,
                3);

            J_anchor_raw->setZero();
        }

        Eigen::Matrix3d d_R_enu_local;

        d_R_enu_local <<
            -sin_yaw, -cos_yaw, 0.0,
             cos_yaw, -sin_yaw, 0.0,
             0.0,      0.0,     0.0;

        for (int i = 0; i < residual_dim_; ++i)
        {
            const GnssDDVectorObservation& obs =
                observations_[static_cast<size_t>(i)];

            const Eigen::Vector3d vec_main_ref =
                obs.ref_sat_pos_ecef
                - P_ecef_main;

            const Eigen::Vector3d vec_main_target =
                obs.target_sat_pos_ecef
                - P_ecef_main;

            const Eigen::Vector3d vec_peer_ref =
                obs.ref_sat_pos_ecef
                - obs.peer_pos_ecef;

            const Eigen::Vector3d vec_peer_target =
                obs.target_sat_pos_ecef
                - obs.peer_pos_ecef;

            const double range_main_ref =
                vec_main_ref.norm();

            const double range_main_target =
                vec_main_target.norm();

            const double range_peer_ref =
                vec_peer_ref.norm();

            const double range_peer_target =
                vec_peer_target.norm();

            if (!(range_main_ref > 1.0) ||
                !(range_main_target > 1.0) ||
                !(range_peer_ref > 1.0) ||
                !(range_peer_target > 1.0))
            {
                return false;
            }

            // Keep the Phase-2G DD geometry and sign convention:
            //
            // h = (rho_M_ref - rho_M_target)
            //   - (rho_N_ref - rho_N_target)
            //
            // e = z - h
            const double predicted_dd =
                (range_main_ref - range_main_target)
                -
                (range_peer_ref - range_peer_target);

            (*r_raw)(i) =
                obs.observed_dd_m
                - predicted_dd;

            if (J_pose_raw ||
                J_yaw_raw ||
                J_anchor_raw)
            {
                const Eigen::Vector3d u_main_ref =
                    vec_main_ref / range_main_ref;

                const Eigen::Vector3d u_main_target =
                    vec_main_target / range_main_target;

                // de / dP_ecef for e = z - h.
                const Eigen::Vector3d residual_gradient_ecef =
                    u_main_ref
                    - u_main_target;

                if (J_pose_raw)
                {
                    J_pose_raw->block<1, 3>(
                        i,
                        0) =
                        residual_gradient_ecef.transpose()
                        * R_ecef_local;
                }

                if (J_yaw_raw)
                {
                    (*J_yaw_raw)(i, 0) =
                        residual_gradient_ecef.dot(
                            R_ecef_enu
                            * d_R_enu_local
                            * P_main);
                }

                if (J_anchor_raw)
                {
                    // Preserve Phase-2G first-order approximation.
                    J_anchor_raw->row(i) =
                        residual_gradient_ecef.transpose();
                }
            }
        }

        return r_raw->allFinite();
    }

    static bool validSigma(double sigma)
    {
        return std::isfinite(sigma)
            && sigma > 0.0;
    }

private:
    GnssDDVectorObservationList observations_;

    int residual_dim_;

    Eigen::MatrixXd covariance_;
    Eigen::MatrixXd chol_lower_;

    // Absolute covariance scale currently applied to this factor.
    // Every newly constructed factor starts from the frozen base R.
    double covariance_scale_ = 1.0;
};

#endif  // GNSS_DD_VECTOR_FACTOR_REALTIME_H_
