#pragma once

#include <array>
#include <cmath>

namespace morphflight {

/// Continuous-time LQR for a 2-state, 1-input system.
///
/// Solves the algebraic Riccati equation via Kleinman iteration:
///   1. start from a stabilizing K
///   2. solve Lyapunov:  (A-BK)^T P + P (A-BK) = -(Q + K^T R K)
///   3. update K <- R^-1 B^T P
///   4. repeat until convergence
///
/// Control law: u = -K * x.
class LqrController {
public:
    using Vec2 = std::array<double, 2>;
    using Mat2 = std::array<std::array<double, 2>, 2>;

    LqrController(const Mat2& A, const Vec2& B,
                  const Vec2& Q_diag, double R)
        : A_(A), B_(B),
          Q_({{{Q_diag[0], 0.0}, {0.0, Q_diag[1]}}}),
          R_(R)
    {
        // --- 1. Find an initial stabilizing gain ---
        Vec2 K = {1.0, 1.0};
        for (int attempt = 0; attempt < 200; ++attempt) {
            if (isStable(A_, B_, K)) break;
            K[0] *= 2.0;
            K[1] *= 2.0;
        }

        // --- 2. Kleinman iteration ---
        for (int iter = 0; iter < 200; ++iter) {
            Mat2 A_cl = closedLoop(A_, B_, K);
            Mat2 M = quadraticCost(K);

            Mat2 P;
            solveLyapunov(A_cl, M, P);

            Vec2 K_new;
            K_new[0] = (B_[0]*P[0][0] + B_[1]*P[1][0]) / R_;
            K_new[1] = (B_[0]*P[0][1] + B_[1]*P[1][1]) / R_;

            double dK = std::abs(K_new[0]-K[0]) + std::abs(K_new[1]-K[1]);
            K = K_new;
            if (dK < 1e-12) break;
        }

        K_ = K;
    }

    double compute(const Vec2& x) const {
        return -(K_[0]*x[0] + K_[1]*x[1]);
    }

    Vec2 gain() const { return K_; }

private:
    Mat2   A_;
    Vec2   B_;
    Mat2   Q_;
    double R_;
    Vec2   K_{};

    Mat2 closedLoop(const Mat2& A, const Vec2& B, const Vec2& K) const {
        return {{
            {{A[0][0] - B[0]*K[0], A[0][1] - B[0]*K[1]}},
            {{A[1][0] - B[1]*K[0], A[1][1] - B[1]*K[1]}}
        }};
    }

    Mat2 quadraticCost(const Vec2& K) const {
        Mat2 M;
        M[0][0] = Q_[0][0] + K[0]*R_*K[0];
        M[0][1] = Q_[0][1] + K[0]*R_*K[1];
        M[1][0] = M[0][1];
        M[1][1] = Q_[1][1] + K[1]*R_*K[1];
        return M;
    }

    static bool isStable(const Mat2& A, const Vec2& B, const Vec2& K) {
        Mat2 A_cl = {{
            {{A[0][0] - B[0]*K[0], A[0][1] - B[0]*K[1]}},
            {{A[1][0] - B[1]*K[0], A[1][1] - B[1]*K[1]}}
        }};
        double tr  = A_cl[0][0] + A_cl[1][1];
        double det = A_cl[0][0]*A_cl[1][1] - A_cl[0][1]*A_cl[1][0];
        return (tr < 0.0) && (det > 0.0);
    }

    /// Solve A^T P + P A = -M for symmetric P (2x2 case).
    static void solveLyapunov(const Mat2& A, const Mat2& M, Mat2& P) {
        const double a11 = A[0][0], a12 = A[0][1];
        const double a21 = A[1][0], a22 = A[1][1];
        const double m11 = M[0][0], m12 = M[0][1], m22 = M[1][1];

        // 3x3 system on (p11, p12, p22):
        // [2a11    2a21     0   ] [p11]   [-m11]
        // [a12     a11+a22  a21 ] [p12] = [-m12]
        // [0       2a12     2a22] [p22]   [-m22]
        double L[3][4] = {
            { 2.0*a11,  2.0*a21,    0.0,       -m11 },
            { a12,      a11+a22,    a21,       -m12 },
            { 0.0,      2.0*a12,    2.0*a22,   -m22 }
        };

        // Gauss-Jordan with partial pivoting
        for (int i = 0; i < 3; ++i) {
            int piv = i;
            for (int k = i+1; k < 3; ++k)
                if (std::abs(L[k][i]) > std::abs(L[piv][i])) piv = k;
            if (std::abs(L[piv][i]) < 1e-15) {
                P = {{{1.0, 0.0}, {0.0, 1.0}}};
                return;
            }
            if (piv != i)
                for (int j = 0; j < 4; ++j) std::swap(L[i][j], L[piv][j]);
            double d = L[i][i];
            for (int j = 0; j < 4; ++j) L[i][j] /= d;
            for (int k = 0; k < 3; ++k) {
                if (k == i) continue;
                double f = L[k][i];
                for (int j = 0; j < 4; ++j) L[k][j] -= f * L[i][j];
            }
        }
        P[0][0] = L[0][3];
        P[0][1] = L[1][3];
        P[1][0] = L[1][3];
        P[1][1] = L[2][3];
    }
};

}  // namespace morphflight
