#include "factor/gnss_dd_vector_factor_realtime.hpp"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <vector>


static double predictDD(
    const GnssDDVectorObservation& obs,
    const double pose[7],
    const double yaw[1],
    const double anchor[3])
{
    const Eigen::Vector3d P_local(
        pose[0],
        pose[1],
        pose[2]);

    const Eigen::Vector3d ref_ecef(
        anchor[0],
        anchor[1],
        anchor[2]);

    const double s =
        std::sin(yaw[0]);

    const double c =
        std::cos(yaw[0]);

    Eigen::Matrix3d R_enu_local;

    R_enu_local <<
        c, -s, 0.0,
        s,  c, 0.0,
        0.0, 0.0, 1.0;

    const Eigen::Matrix3d R_ecef_enu =
        ecef2rotation(ref_ecef);

    const Eigen::Vector3d P_ecef =
        ref_ecef
        + R_ecef_enu
            * R_enu_local
            * P_local;

    const double main_ref =
        (obs.ref_sat_pos_ecef - P_ecef).norm();

    const double main_tar =
        (obs.target_sat_pos_ecef - P_ecef).norm();

    const double peer_ref =
        (obs.ref_sat_pos_ecef - obs.peer_pos_ecef).norm();

    const double peer_tar =
        (obs.target_sat_pos_ecef - obs.peer_pos_ecef).norm();

    return
        (main_ref - main_tar)
        -
        (peer_ref - peer_tar);
}


static Eigen::VectorXd evaluateResidual(
    const GnssDDVectorFactorRealtime& factor,
    const double pose[7],
    const double speed_bias[9],
    const double yaw[1],
    const double anchor[3])
{
    const double* parameters[4] = {
        pose,
        speed_bias,
        yaw,
        anchor
    };

    std::vector<double> residual(
        static_cast<size_t>(
            factor.residualDimension()),
        0.0);

    if (!factor.Evaluate(
            parameters,
            residual.data(),
            nullptr))
    {
        throw std::runtime_error(
            "Factor residual evaluation failed");
    }

    return Eigen::Map<Eigen::VectorXd>(
        residual.data(),
        factor.residualDimension());
}


int main()
{
    std::cout
        << "================================================================================================\n"
        << "PHASE 2H-5 — STANDALONE VECTOR DD FACTOR TEST\n"
        << "================================================================================================\n";

    bool all_pass = true;
    bool peer_all_pass = true;

    const Eigen::Vector3d ref_sat(
        15600000.0,
        7540000.0,
        20140000.0);

    const std::array<Eigen::Vector3d, 5> targets = {{
        Eigen::Vector3d(18760000.0, 13400000.0,   5000000.0),
        Eigen::Vector3d(17610000.0,-14630000.0, 13480000.0),
        Eigen::Vector3d(-13400000.0,18760000.0, 13400000.0),
        Eigen::Vector3d(-20180000.0, 3000000.0, 15600000.0),
        Eigen::Vector3d( 5000000.0,-26560000.0,  4000000.0)
    }};

    const std::array<int, 5> target_ids = {{
        14, 17, 22, 30, 31
    }};

    const std::array<double, 5> sigma_M_tar = {{
        1.20, 0.50, 1.00, 0.80, 1.40
    }};

    const std::array<double, 5> sigma_N_tar = {{
        0.70, 1.40, 0.90, 1.10, 1.30
    }};

    const std::array<double, 5> weight = {{
        0.80, 0.50, 1.00, 0.65, 0.90
    }};

    const std::array<double, 5> desired_raw_residual = {{
         2.40,
        -1.10,
         0.70,
         1.80,
        -0.90
    }};

    double pose[7] = {
        10.0, -5.0, 2.0,
        0.0, 0.0, 0.0, 1.0
    };

    double speed_bias[9] = {
        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0
    };

    double yaw[1] = {
        0.35
    };

    double anchor[3] = {
        -2414266.9228,
         5386768.9938,
         2407460.0345
    };

    const Eigen::Vector3d peer_pos =
        Eigen::Vector3d(
            anchor[0],
            anchor[1],
            anchor[2])
        +
        Eigen::Vector3d(
            20.0,
            -10.0,
            5.0);

    for (int m = 1; m <= 5; ++m)
    {
        GnssDDVectorObservationList obs_list;

        for (int i = 0; i < m; ++i)
        {
            GnssDDVectorObservation obs;

            obs.ref_sat_id = 6;
            obs.target_sat_id =
                target_ids[static_cast<size_t>(i)];

            obs.ref_sat_pos_ecef =
                ref_sat;

            obs.target_sat_pos_ecef =
                targets[static_cast<size_t>(i)];

            obs.peer_pos_ecef =
                peer_pos;

            obs.sigma_ref_master_m =
                0.80;

            obs.sigma_ref_peer_m =
                1.10;

            obs.sigma_target_master_m =
                sigma_M_tar[static_cast<size_t>(i)];

            obs.sigma_target_peer_m =
                sigma_N_tar[static_cast<size_t>(i)];

            obs.quality_weight =
                weight[static_cast<size_t>(i)];

            const double predicted =
                predictDD(
                    obs,
                    pose,
                    yaw,
                    anchor);

            obs.observed_dd_m =
                predicted
                +
                desired_raw_residual[
                    static_cast<size_t>(i)];

            obs_list.push_back(obs);
        }

        GnssDDVectorFactorRealtime factor(
            obs_list);

        const double* parameters[4] = {
            pose,
            speed_bias,
            yaw,
            anchor
        };

        // ----------------------------------------------------
        // 1. Raw residual validation
        // ----------------------------------------------------

        Eigen::VectorXd raw;

        const bool raw_ok =
            factor.getRawResiduals(
                parameters,
                &raw);

        double raw_error = 0.0;

        if (raw_ok)
        {
            for (int i = 0; i < m; ++i)
            {
                raw_error =
                    std::max(
                        raw_error,
                        std::abs(
                            raw(i)
                            -
                            desired_raw_residual[
                                static_cast<size_t>(i)]));
            }
        }
        else
        {
            raw_error =
                std::numeric_limits<double>::infinity();
        }

        // ----------------------------------------------------
        // 2. Covariance validation
        // ----------------------------------------------------

        const Eigen::MatrixXd& Sigma =
            factor.covariance();

        const double v_ref =
            0.80 * 0.80
            +
            1.10 * 1.10;

        double covariance_error = 0.0;

        for (int i = 0; i < m; ++i)
        {
            const double v_i =
                sigma_M_tar[static_cast<size_t>(i)]
                    * sigma_M_tar[static_cast<size_t>(i)]
                +
                sigma_N_tar[static_cast<size_t>(i)]
                    * sigma_N_tar[static_cast<size_t>(i)];

            for (int j = 0; j < m; ++j)
            {
                double expected =
                    v_ref;

                if (i == j)
                    expected += v_i;

                expected /=
                    std::sqrt(
                        weight[static_cast<size_t>(i)]
                        *
                        weight[static_cast<size_t>(j)]);

                covariance_error =
                    std::max(
                        covariance_error,
                        std::abs(
                            Sigma(i, j)
                            - expected));
            }
        }

        // ----------------------------------------------------
        // 3. Evaluate analytical whitened Jacobians
        // ----------------------------------------------------

        std::vector<double> residual(
            static_cast<size_t>(m),
            0.0);

        std::vector<double> J_pose_buf(
            static_cast<size_t>(m) * 7,
            0.0);

        std::vector<double> J_speed_buf(
            static_cast<size_t>(m) * 9,
            0.0);

        std::vector<double> J_yaw_buf(
            static_cast<size_t>(m),
            0.0);

        std::vector<double> J_anchor_buf(
            static_cast<size_t>(m) * 3,
            0.0);

        double* jacobians[4] = {
            J_pose_buf.data(),
            J_speed_buf.data(),
            J_yaw_buf.data(),
            J_anchor_buf.data()
        };

        const bool eval_ok =
            factor.Evaluate(
                parameters,
                residual.data(),
                jacobians);

        Eigen::Map<
            Eigen::Matrix<
                double,
                Eigen::Dynamic,
                7,
                Eigen::RowMajor
            >
        > J_pose(
            J_pose_buf.data(),
            m,
            7);

        Eigen::Map<
            Eigen::Matrix<
                double,
                Eigen::Dynamic,
                9,
                Eigen::RowMajor
            >
        > J_speed(
            J_speed_buf.data(),
            m,
            9);

        Eigen::Map<
            Eigen::Matrix<
                double,
                Eigen::Dynamic,
                1
            >
        > J_yaw(
            J_yaw_buf.data(),
            m,
            1);

        // ----------------------------------------------------
        // 4. Mahalanobis / whitened cost equivalence
        // ----------------------------------------------------

        const Eigen::VectorXd r_white =
            Eigen::Map<Eigen::VectorXd>(
                residual.data(),
                m);

        Eigen::LLT<Eigen::MatrixXd> llt(
            Sigma);

        const double cost_white =
            r_white.squaredNorm();

        const double cost_mahal =
            raw.dot(
                llt.solve(raw));

        const double cost_error =
            std::abs(
                cost_white
                - cost_mahal);

        // ----------------------------------------------------
        // 5. Position finite difference
        // ----------------------------------------------------

        const double eps_pos =
            1.0e-3;

        double max_position_fd_error =
            0.0;

        for (int k = 0; k < 3; ++k)
        {
            double pose_p[7];
            double pose_m[7];

            std::copy(
                pose,
                pose + 7,
                pose_p);

            std::copy(
                pose,
                pose + 7,
                pose_m);

            pose_p[k] += eps_pos;
            pose_m[k] -= eps_pos;

            const Eigen::VectorXd rp =
                evaluateResidual(
                    factor,
                    pose_p,
                    speed_bias,
                    yaw,
                    anchor);

            const Eigen::VectorXd rm =
                evaluateResidual(
                    factor,
                    pose_m,
                    speed_bias,
                    yaw,
                    anchor);

            const Eigen::VectorXd fd =
                (rp - rm)
                / (2.0 * eps_pos);

            max_position_fd_error =
                std::max(
                    max_position_fd_error,
                    (fd - J_pose.col(k))
                        .cwiseAbs()
                        .maxCoeff());
        }

        // ----------------------------------------------------
        // 6. Yaw finite difference
        // ----------------------------------------------------

        // Finite-difference step frozen after epsilon-sweep validation.
        //
        // GNSS ranges are O(1e7 m); excessively small yaw steps
        // produce round-off/cancellation in central differences.
        // The independent Phase-2H-5E1 sweep identified 1e-3 rad
        // as the stable minimum-error region for m=1..5.
        const double eps_yaw =
            1.0e-3;

        double yaw_p[1] = {
            yaw[0] + eps_yaw
        };

        double yaw_m[1] = {
            yaw[0] - eps_yaw
        };

        const Eigen::VectorXd ryp =
            evaluateResidual(
                factor,
                pose,
                speed_bias,
                yaw_p,
                anchor);

        const Eigen::VectorXd rym =
            evaluateResidual(
                factor,
                pose,
                speed_bias,
                yaw_m,
                anchor);

        const Eigen::VectorXd fd_yaw =
            (ryp - rym)
            / (2.0 * eps_yaw);

        const double max_yaw_fd_error =
            (fd_yaw - J_yaw.col(0))
                .cwiseAbs()
                .maxCoeff();

        // ----------------------------------------------------
        // 7. Frozen zero blocks
        // ----------------------------------------------------

        const double quaternion_jac_error =
            J_pose.block(
                0,
                3,
                m,
                4)
                .cwiseAbs()
                .maxCoeff();

        const double speed_bias_jac_error =
            J_speed
                .cwiseAbs()
                .maxCoeff();

        // ----------------------------------------------------
        // 8. m=1 exact scalar Eq18/Eq22 reduction
        // ----------------------------------------------------

        double scalar_reduction_error =
            0.0;

        if (m == 1)
        {
            const double v_target =
                sigma_M_tar[0] * sigma_M_tar[0]
                +
                sigma_N_tar[0] * sigma_N_tar[0];

            const double expected_sqrt_info =
                std::sqrt(
                    weight[0]
                    /
                    (v_ref + v_target));

            const double expected_white =
                expected_sqrt_info
                *
                raw(0);

            scalar_reduction_error =
                std::abs(
                    residual[0]
                    - expected_white);
        }

        const bool dim_pass =
            raw_ok
            &&
            eval_ok
            &&
            llt.info() == Eigen::Success
            &&
            raw_error < 1.0e-6
            &&
            covariance_error < 1.0e-12
            &&
            cost_error < 1.0e-10
            &&
            max_position_fd_error < 1.0e-4
            &&
            max_yaw_fd_error < 5.0e-4
            &&
            quaternion_jac_error < 1.0e-12
            &&
            speed_bias_jac_error < 1.0e-12
            &&
            scalar_reduction_error < 1.0e-10;

        all_pass =
            all_pass && dim_pass;

        std::cout
            << std::setprecision(12)
            << "\nDIM=" << m
            << "\nRAW_ERROR=" << raw_error
            << "\nCOVARIANCE_ERROR=" << covariance_error
            << "\nCOST_ERROR=" << cost_error
            << "\nPOSITION_FD_ERROR=" << max_position_fd_error
            << "\nYAW_FD_ERROR=" << max_yaw_fd_error
            << "\nQUATERNION_JAC_ERROR=" << quaternion_jac_error
            << "\nSPEED_BIAS_JAC_ERROR=" << speed_bias_jac_error
            << "\nSCALAR_REDUCTION_ERROR=" << scalar_reduction_error
            << "\nDIM_PASS=" << std::boolalpha << dim_pass
            << "\n";

        // ==================================================================
        // PHASE2H_PEER_COVARIANCE_TEST_V1
        // Nonzero peer-position covariance: numerical model, PSD,
        // Mahalanobis whitening and pose Jacobian consistency.
        // No changes to the production optimizer or factor.
        // ==================================================================
        {
            const double peer_fd_step_m = 0.5;
            const std::array<double, 4> peer_sigmas_m = {{
                0.05, 0.50, 2.0, 10.0
            }};

            // Independent verification of the peer geometric Jacobian:
            // derivative of predictDD() with respect to the fixed peer XYZ.
            Eigen::MatrixXd J_peer_geom(m, 3);
            Eigen::MatrixXd J_peer_fd(m, 3);
            for (int i = 0; i < m; ++i)
            {
                const GnssDDVectorObservation& obs =
                    obs_list[static_cast<size_t>(i)];
                const Eigen::Vector3d u_ref =
                    (obs.ref_sat_pos_ecef - obs.peer_pos_ecef).normalized();
                const Eigen::Vector3d u_target =
                    (obs.target_sat_pos_ecef - obs.peer_pos_ecef).normalized();
                J_peer_geom.row(i) = (u_ref - u_target).transpose();

                for (int k = 0; k < 3; ++k)
                {
                    GnssDDVectorObservation obs_plus = obs;
                    GnssDDVectorObservation obs_minus = obs;
                    obs_plus.peer_pos_ecef(k) += peer_fd_step_m;
                    obs_minus.peer_pos_ecef(k) -= peer_fd_step_m;
                    J_peer_fd(i, k) =
                        (predictDD(obs_plus, pose, yaw, anchor)
                        - predictDD(obs_minus, pose, yaw, anchor))
                        / (2.0 * peer_fd_step_m);
                }
            }
            const double peer_jac_fd_error =
                (J_peer_geom - J_peer_fd).cwiseAbs().maxCoeff();

            // Explicit sigma=0 regression.  The pre-existing test above
            // already checks Sigma against the independent Eq. (18) formula.
            GnssDDVectorObservationList zero_sigma_obs = obs_list;
            for (auto& obs : zero_sigma_obs)
                obs.peer_pos_sigma_m = 0.0;
            const GnssDDVectorFactorRealtime zero_sigma_factor(zero_sigma_obs);
            const double zero_sigma_cov_error =
                (zero_sigma_factor.covariance() - Sigma)
                    .cwiseAbs().maxCoeff();
            const bool zero_sigma_pass =
                zero_sigma_cov_error < 1.0e-12;
            peer_all_pass = peer_all_pass && zero_sigma_pass;
            all_pass = all_pass && zero_sigma_pass;
            std::cout << std::setprecision(12)
                << "PEER_ZERO_SIGMA_DIM=" << m
                << " COV_ERROR=" << zero_sigma_cov_error
                << " PASS=" << std::boolalpha << zero_sigma_pass << "\n";

            // Recover the *unwhitened* pose Jacobian from the established
            // sigma=0 factor; the raw model does not depend on peer sigma.
            const Eigen::MatrixXd L_base = llt.matrixL();
            const Eigen::MatrixXd J_pose_raw_from_base = L_base * J_pose;

            for (double peer_sigma_m : peer_sigmas_m)
            {
                GnssDDVectorObservationList peer_obs = obs_list;
                for (auto& obs : peer_obs)
                    obs.peer_pos_sigma_m = peer_sigma_m;

                const GnssDDVectorFactorRealtime peer_factor(peer_obs);
                const Eigen::MatrixXd& R_actual = peer_factor.covariance();
                const Eigen::MatrixXd R_peer =
                    (peer_sigma_m * peer_sigma_m)
                        * (J_peer_geom * J_peer_geom.transpose());
                const Eigen::MatrixXd R_expected = Sigma + R_peer;
                const double aug_cov_error =
                    (R_actual - R_expected).cwiseAbs().maxCoeff();
                const Eigen::MatrixXd delta_R = R_actual - Sigma;
                Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_delta(delta_R);
                const bool eig_ok = eig_delta.info() == Eigen::Success;
                const double min_peer_eigenvalue = eig_ok ?
                    eig_delta.eigenvalues().minCoeff() :
                    -std::numeric_limits<double>::infinity();
                const double psd_tolerance = 1.0e-9 *
                    std::max(1.0, R_peer.cwiseAbs().maxCoeff());
                const bool peer_psd_ok = eig_ok &&
                    min_peer_eigenvalue >= -psd_tolerance;
                const bool positive_increase =
                    delta_R.diagonal().maxCoeff() > 0.0;

                Eigen::LLT<Eigen::MatrixXd> peer_llt(R_actual);
                const bool chol_ok = peer_llt.info() == Eigen::Success;

                Eigen::VectorXd peer_raw;
                const bool raw_aug_ok =
                    peer_factor.getRawResiduals(parameters, &peer_raw);
                const double raw_aug_error = raw_aug_ok ?
                    (peer_raw - raw).cwiseAbs().maxCoeff() :
                    std::numeric_limits<double>::infinity();

                std::vector<double> white_buffer(
                    static_cast<size_t>(m), 0.0);
                std::vector<double> pose_jac_buffer(
                    static_cast<size_t>(m) * 7, 0.0);
                double* aug_jacobians[4] = {
                    pose_jac_buffer.data(), nullptr, nullptr, nullptr
                };
                const bool aug_eval_ok = peer_factor.Evaluate(
                    parameters, white_buffer.data(), aug_jacobians);
                const Eigen::VectorXd r_aug_white =
                    Eigen::Map<Eigen::VectorXd>(white_buffer.data(), m);
                const Eigen::Map<
                    const Eigen::Matrix<double, Eigen::Dynamic, 7,
                        Eigen::RowMajor>
                > J_pose_aug(pose_jac_buffer.data(), m, 7);

                double white_res_error =
                    std::numeric_limits<double>::infinity();
                double white_pose_jac_error =
                    std::numeric_limits<double>::infinity();
                double mahal_error =
                    std::numeric_limits<double>::infinity();
                if (chol_ok && aug_eval_ok && raw_aug_ok)
                {
                    const Eigen::MatrixXd L_aug = peer_llt.matrixL();
                    const Eigen::VectorXd r_expected_white =
                        L_aug.triangularView<Eigen::Lower>().solve(raw);
                    white_res_error = (r_aug_white - r_expected_white)
                        .cwiseAbs().maxCoeff();
                    const Eigen::MatrixXd J_expected_white =
                        L_aug.triangularView<Eigen::Lower>()
                            .solve(J_pose_raw_from_base);
                    white_pose_jac_error =
                        (J_pose_aug - J_expected_white)
                            .cwiseAbs().maxCoeff();
                    mahal_error = std::abs(
                        r_aug_white.squaredNorm()
                        - raw.dot(peer_llt.solve(raw)));
                }
                const bool peer_case_pass =
                    zero_sigma_pass &&
                    aug_cov_error < 1.0e-9 &&
                    peer_jac_fd_error < 1.0e-6 &&
                    peer_psd_ok && positive_increase && chol_ok &&
                    raw_aug_error < 1.0e-9 &&
                    aug_eval_ok &&
                    white_res_error < 1.0e-9 &&
                    white_pose_jac_error < 1.0e-9 &&
                    mahal_error < 1.0e-9;
                peer_all_pass = peer_all_pass && peer_case_pass;
                all_pass = all_pass && peer_case_pass;
                std::cout << std::setprecision(12)
                    << "PEER_DIM=" << m
                    << " SIGMA_M=" << peer_sigma_m
                    << " COV_ERROR=" << aug_cov_error
                    << " JPEER_FD_ERROR=" << peer_jac_fd_error
                    << " PSD_MIN_EIG=" << min_peer_eigenvalue
                    << " RAW_ERROR=" << raw_aug_error
                    << " WHITE_RES_ERROR=" << white_res_error
                    << " WHITE_JAC_ERROR=" << white_pose_jac_error
                    << " MAHAL_ERROR=" << mahal_error
                    << " PEER_PASS=" << std::boolalpha << peer_case_pass
                    << "\n";
            }

            // Expected rejection: inconsistent state among DD rows that
            // share the same peer PVT estimate (m >= 2).
            if (m >= 2)
            {
                GnssDDVectorObservationList valid_group = obs_list;
                for (auto& obs : valid_group)
                    obs.peer_pos_sigma_m = 0.50;
                auto rejects_group = [](
                    const GnssDDVectorObservationList& candidates) -> bool
                {
                    try
                    {
                        GnssDDVectorFactorRealtime should_reject(candidates);
                        return false;
                    }
                    catch (const std::exception&)
                    {
                        return true;
                    }
                };
                GnssDDVectorObservationList bad_sigma = valid_group;
                bad_sigma[1].peer_pos_sigma_m += 0.25;
                GnssDDVectorObservationList bad_position = valid_group;
                bad_position[1].peer_pos_ecef.x() += 0.05;
                GnssDDVectorObservationList bad_negative = valid_group;
                bad_negative[0].peer_pos_sigma_m = -0.25;
                GnssDDVectorObservationList bad_nan = valid_group;
                bad_nan[0].peer_pos_sigma_m =
                    std::numeric_limits<double>::quiet_NaN();

                const bool reject_sigma = rejects_group(bad_sigma);
                const bool reject_position = rejects_group(bad_position);
                const bool reject_negative = rejects_group(bad_negative);
                const bool reject_nan = rejects_group(bad_nan);
                const bool rejection_pass = reject_sigma && reject_position
                    && reject_negative && reject_nan;
                peer_all_pass = peer_all_pass && rejection_pass;
                all_pass = all_pass && rejection_pass;
                std::cout << "PEER_GROUP_DIM=" << m
                    << " REJECT_SIGMA=" << std::boolalpha << reject_sigma
                    << " REJECT_POSITION=" << reject_position
                    << " REJECT_NEGATIVE=" << reject_negative
                    << " REJECT_NAN=" << reject_nan
                    << " GROUP_PASS=" << rejection_pass << "\n";
            }
        }
    }

    std::cout
        << "\n================================================================================================\n"
        << "PHASE2H5_VECTOR_FACTOR_STANDALONE_PASS="
        << std::boolalpha
        << all_pass
        << "\n================================================================================================\n";

    std::cout << "\nPHASE2H_PEER_COVARIANCE_PASS="
              << std::boolalpha << peer_all_pass << "\n";

    return all_pass ? 0 : 1;
}
