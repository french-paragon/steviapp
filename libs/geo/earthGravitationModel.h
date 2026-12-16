#ifndef EARTHGRAVITATIONMODEL_H
#define EARTHGRAVITATIONMODEL_H

#include <cmath>
#include <vector>
#include <assert.h>
#include <cstdint>

#include <ceres/jet.h>

namespace StereoVisionApp {
namespace Geo {

/*!
 * \brief LegendrePolynomStable implement a numerically stable scheme to evaluate Associated Legendre polynomials for spherical harmonics computations
 * \param l the parameter of the ordinary Legendre polynomial
 * \param m the parameter of the modified Legendre polynomial
 * \param x the coefficient of the polynomial
 * \return the estimated value of the polynomial, or nan in case of error
 *
 * This implementation is derived from the recommanded implementation from the book
 * NUMERICAL RECIPES IN C: THE ART OF SCIENTIFIC COMPUTING (ISBN 0-521-43108-5)
 */
template<typename T>
T LegendrePolynomSphericalHarmonicsStable(int l, int m, T x) {

    static_assert(std::is_floating_point_v<T>, "Function expect a floating point value");

    T fact,pll,pmm,pmmp1,somx2;

    int i,ll;

    if (m < 0 or m > l or std::abs(x) > 1.0) {
        return std::nan("");
    }

    pmm=1.0;

    if (m > 0) {
        somx2=std::sqrt((1.0-x)*(1.0+x));
        fact=1.0;

        for (i=1;i<=m;i++) {
            pmm *= -fact*somx2;
            fact += 2.0;
        }
    }

    if (l == m) {
        return pmm;
    } else {

        pmmp1=x*(2*m+1)*pmm;

        if (l == (m+1)) {
            return pmmp1;
        } else {

            for (ll=m+2;ll<=l;ll++) {
                pll=(x*(2*ll-1)*pmmp1-(ll+m-1)*pmm)/(ll-m);
                pmm=pmmp1;
                pmmp1=pll;

            }

            return pll;
        }
    }
}

/*!
 * \brief The LegendrePolynomSphericalHarmonicsStableCachedEvaluator class compute Associated Legendre polynomials for spherical harmonics computations, with a cache to speed up computations
 *
 * This class is supposed to provide a speedup, compared to the reference implementation, when a large number of
 * spherical harmonics needs to be computed all at once. It cache the values of previous polynomials in the recursion formula.
 */
template <typename T>
class LegendrePolynomSphericalHarmonicsStableCachedEvaluator {
public:
    LegendrePolynomSphericalHarmonicsStableCachedEvaluator(int p_maxL, int p_maxM, T x) {

        int maxL = std::max(0, p_maxL);
        int maxM = std::max(0, p_maxM);
        maxM = std::min(maxL, maxM); //we cannot have maxM > maxL
        _maxL = maxL;
        _x = x;

        size_t cacheSize;
        if (maxL >= maxM) {
            cacheSize = size_t(maxL+1)*size_t(maxM+1) - size_t(maxM+1)*size_t(maxM)/2;
        } else {
            cacheSize = size_t(maxL+2)*size_t(maxL+1)/2;
        }

        _cached_values.resize(cacheSize);

        _cache_ptr_per_m.resize(maxM+1);
        _cached_up_to.resize(maxM+1);

        for (int i = 0; i <= maxM; i++) {
            int delta = i*(maxL+1) - i*(i-1)/2;
            assert(delta >= 0 and delta < cacheSize);
            _cache_ptr_per_m[i] = _cached_values.data() + delta;
            _cached_up_to[i] = -1;
        }
    }

    inline int maxL() const {
        return _maxL;
    }

    inline int maxM() const {
        return _cached_up_to.size();
    }

    T operator()(int l, int m) const {

        if (m < 0 or m > l or l > maxL() or m > maxM() or std::abs(_x) > 1.0) {
            return std::nan("");
        }

        if (_cached_up_to[m] >= l) {
            return _cache_ptr_per_m[m][l-m];
        }

        if (l == m) {

            T pmm = 1.0;

            T somx2 = std::sqrt((1.0-_x)*(1.0+_x));
            T fact = 1.0;

            for (int i = 1; i <= m; i++) {
                pmm *= -fact*somx2;
                fact += 2.0;
            }

            _cached_up_to[m] = m;
            _cache_ptr_per_m[m][0] = pmm;
            return pmm;
        }

        if (l == m+1) {

            T previous = operator()(l-1,m);

            T val = _x*(2*m+1)*previous;

            _cached_up_to[m] = m+1;
            _cache_ptr_per_m[m][1] = val;
            return val;
        }

        T previous2 = operator()(l-2,m);
        T previous1 = operator()(l-1,m);

        T val = (_x*(2*l-1)*previous1 - (l+m-1)*previous2)/(l-m);

        _cached_up_to[m] = l;
#ifndef NDEBUG
        do {
            T* cachePtr = _cache_ptr_per_m[m]+l-m;
            T* basePtr = _cached_values.data();
            intptr_t dist = reinterpret_cast<intptr_t>(cachePtr)
                        - reinterpret_cast<intptr_t>(cachePtr);
            assert(dist >= 0 and dist < _cached_values.size());
        } while (false);
#endif
        _cache_ptr_per_m[m][l-m] = val;
        return val;
    }

protected :

    T _x;
    int _maxL;
    mutable std::vector<T> _cached_values;
    mutable std::vector<T*> _cache_ptr_per_m;
    mutable std::vector<int> _cached_up_to;
};


/*!
 * \brief The LegendrePolynomSphericalHarmonicsStableCachedEvaluator class compute Associated Legendre functions, with angle as parameter, for spherical harmonics computations, with a cache to speed up computations
 *
 * This class is supposed to provide a speedup, compared to the reference implementation, when a large number of
 * spherical harmonics needs to be computed all at once. It cache the values of previous polynomials in the recursion formula.
 */
template <typename T>
class LegendreFunctionSphericalHarmonicsStableCachedEvaluator {
public:
    LegendreFunctionSphericalHarmonicsStableCachedEvaluator(int p_maxL, int p_maxM, T theta) {

        int maxL = std::max(0, p_maxL);
        int maxM = std::max(0, p_maxM);
        maxM = std::min(maxL, maxM); //we cannot have maxM > maxL
        _maxL = maxL;
        _theta = theta;
        _sin_theta = sin(theta);
        _cos_theta = cos(theta);

        size_t cacheSize;
        if (maxL >= maxM) {
            cacheSize = size_t(maxL+1)*size_t(maxM+1) - size_t(maxM+1)*size_t(maxM)/2;
        } else {
            cacheSize = size_t(maxL+2)*size_t(maxL+1)/2;
        }

        _cached_values.resize(cacheSize);

        _cache_ptr_per_m.resize(maxM+1);
        _cached_up_to.resize(maxM+1);

        for (int i = 0; i <= maxM; i++) {
            int delta = i*(maxL+1) - i*(i-1)/2;
            assert(delta >= 0 and delta < cacheSize);
            _cache_ptr_per_m[i] = _cached_values.data() + delta;
            _cached_up_to[i] = -1;
        }
    }

    inline int maxL() const {
        return _maxL;
    }

    inline int maxM() const {
        return _cached_up_to.size();
    }

    T operator()(int l, int m) const {

        if (m < 0 or m > l or l > maxL() or m > maxM()) {
            return T(std::nan(""));
        }

        if (_cached_up_to[m] >= l) {
            return _cache_ptr_per_m[m][l-m];
        }

        if (l == m) {

            T pmm = T(1.0);
            if (l > 0) {
                T previous = operator()(l-1,l-1);
                T scale = (l > 1) ? T(std::sqrt((2.*m+1)/(2.*m))) : T(std::sqrt(3));
                pmm = _sin_theta*scale*previous;
            }

            _cached_up_to[m] = m;
            _cache_ptr_per_m[m][0] = pmm;
            return pmm;
        }

        T a = T(std::sqrt(((2.*l-1)*(2.*l+1))/((l-m)*(l+m))));

        if (l == m+1) {

            T previous = operator()(l-1,m);

            T val = _cos_theta*a*previous;

            _cached_up_to[m] = m+1;
            _cache_ptr_per_m[m][1] = val;
            return val;
        }

        T b = T(std::sqrt(((2.*l+1)*(l+m-1)*(l-m-1))/((l-m)*(l+m)*(2.*l-3.))));

        T previous2 = operator()(l-2,m);
        T previous1 = operator()(l-1,m);

        T val = _cos_theta*a*previous1 - b*previous2;

        _cached_up_to[m] = l;
#ifndef NDEBUG
        do {
            T* cachePtr = _cache_ptr_per_m[m]+l-m;
            T* basePtr = _cached_values.data();
            intptr_t dist = reinterpret_cast<intptr_t>(cachePtr)
                            - reinterpret_cast<intptr_t>(cachePtr);
            assert(dist >= 0 and dist < _cached_values.size());
        } while (false);
#endif
        _cache_ptr_per_m[m][l-m] = val;
        return val;
    }

protected :

    T _theta;
    T _sin_theta;
    T _cos_theta;
    int _maxL;
    mutable std::vector<T> _cached_values;
    mutable std::vector<T*> _cache_ptr_per_m;
    mutable std::vector<int> _cached_up_to;
};

template<typename T>
class GeopotentialSphericalHarmonicModel {

public:

    struct CoeffLine {
        int l;
        int m;
        double C;
        double S;
    };

    template<typename StreamT>
    static GeopotentialSphericalHarmonicModel<T> buildGeopotentialSphericalHarmonicModelFromGFC(StreamT & inStream) {
        using std::getline;

        std::string line;

        bool isReadingCoeffs = false;

        std::string gravityEntry = "earth_gravity_constant";
        std::string radiusEntry = "radius";
        std::string degreeEntry = "max_degree";
        std::string endOfHeadEntry = "end_of_head";
        std::string expectedKeyEntry = "gfc";

        double GM = std::nan("");
        double a = std::nan("");
        int degree = -1;

        std::vector<CoeffLine> coefficients;

        while (getline(inStream, line)) {

            if (line.empty()) {
                continue;
            }

            if (isReadingCoeffs) {

                if (line.substr(0, expectedKeyEntry.size()) != expectedKeyEntry) {
                    continue;
                }

                std::string cutted = line.substr(expectedKeyEntry.size(), line.size());

                std::stringstream sstream(cutted);

                CoeffLine line;

                sstream >> line.l;
                sstream >> line.m;
                sstream >> line.C;
                sstream >> line.S;

                coefficients.push_back(line);

            } else {

                if (line.substr(0, gravityEntry.size()) == gravityEntry) {
                    GM = stod(line.substr(gravityEntry.size(), line.size()));
                }

                if (line.substr(0, radiusEntry.size()) == radiusEntry) {
                    a = stod(line.substr(radiusEntry.size(), line.size()));
                }

                if (line.substr(0, degreeEntry.size()) == degreeEntry) {
                    degree = stoi(line.substr(degreeEntry.size(), line.size()));
                }

                if (line.substr(0, endOfHeadEntry.size()) == endOfHeadEntry) {
                    isReadingCoeffs = true;
                    if (degree > 0) {
                        coefficients.reserve(degree);
                    }
                    continue;
                }
            }

        }

        return GeopotentialSphericalHarmonicModel(a, GM, coefficients);

    }

    GeopotentialSphericalHarmonicModel() {

    }
    GeopotentialSphericalHarmonicModel(T const& a, T const& GM, std::vector<CoeffLine> const& coefficients) :
        _a(a),
        _GM(GM),
        _coefficients(coefficients)
    {
        cacheLegendreFunctionsDegree();
    }

    GeopotentialSphericalHarmonicModel(T const& a, T const& GM, std::vector<CoeffLine> && coefficients) :
        _a(a),
        _GM(GM),
        _coefficients(std::move(coefficients))
    {
        cacheLegendreFunctionsDegree();
    }

    GeopotentialSphericalHarmonicModel(GeopotentialSphericalHarmonicModel const& other) :
        _a(other.a),
        _GM(other.GM),
        _coefficients(other.coefficients)
    {
        cacheLegendreFunctionsDegree();
    }

    GeopotentialSphericalHarmonicModel(GeopotentialSphericalHarmonicModel && other) :
        _a(other.a),
        _GM(other.GM),
        _coefficients(std::move(other.coefficients))
    {
        cacheLegendreFunctionsDegree();
    }

    std::array<T, 3> evaluateGravityVector(std::array<T, 3> const& ecefPos, bool withRotation = true) {

        T r = std::sqrt(ecefPos[0]*ecefPos[0] + ecefPos[1]*ecefPos[1] + ecefPos[2]*ecefPos[2]);
        T t = std::atan2(std::sqrt(ecefPos[0]*ecefPos[0] + ecefPos[1]*ecefPos[1]), ecefPos[2]);
        T lambda = std::atan2(ecefPos[1], ecefPos[0]);

        ceres::Jet<T,1> theta;
        theta.a = t;
        theta.v[0] = 1;

        LegendreFunctionSphericalHarmonicsStableCachedEvaluator<ceres::Jet<T,1>> evaluator(_max_l, _max_m, theta);

        std::array<T, 3> diff_spherical = {0,0,0}; //dV/dr dV/dLamba dV/dTheta

        int maxCachedScaleId = 0;
        std::vector<T> cachedScales(_max_l+1);
        cachedScales[0] = 1;

        T radius_scale = _a/r;

        T Gscale = _GM/r;

        //V(r, lambda, theta) = GM/r * (sum_n=0^maxCoeff (a/r)^n (sum_m=0^n c_nm Pnm(cos(theta)) cos(m*lambda) + s_nm Pnm(cos(theta)) sin(m*lambda)) )

        for (CoeffLine const& coeffs : _coefficients) {

            if (maxCachedScaleId < coeffs.l) {
                for (int i = maxCachedScaleId + 1; i <= coeffs.l; i++) {
                    cachedScales[i] = radius_scale*cachedScales[i-1];
                }
                maxCachedScaleId = coeffs.l;
            }

            ceres::Jet<T,1> P = evaluator(coeffs.l, coeffs.m);
            T ml = coeffs.m*lambda;
            T s = cachedScales[coeffs.l];

            diff_spherical[0] += -(coeffs.l+1) * 1/r * Gscale * s*(coeffs.C*P.a*cos(ml) + coeffs.S*P.a*sin(ml));
            diff_spherical[1] += Gscale * s*coeffs.m*(coeffs.S*P.a*cos(ml) - coeffs.C*P.a*sin(ml));
            diff_spherical[2] -= Gscale * s*(coeffs.C*P.v[0]*cos(ml) + coeffs.S*P.v[0]*sin(ml)); //minus sign to account for colatitude
        }

        T invScaleTheta = r;
        T invScaleLambda = r*std::sin(t);

        if (std::abs(invScaleLambda) > std::numeric_limits<T>::epsilon() * r) {
            diff_spherical[1] /= invScaleLambda;
        } else {
            diff_spherical[1] = 0;
        }

        diff_spherical[2] /= invScaleTheta;

        //convert back to cartesian

        std::array<T, 3> diff = {std::sin(t)*std::cos(lambda)*diff_spherical[0] - std::sin(lambda)*diff_spherical[1] - std::cos(t)*std::cos(lambda)*diff_spherical[2],
                                 std::sin(t)*std::sin(lambda)*diff_spherical[0] + std::cos(lambda)*diff_spherical[1] - std::cos(t)*std::sin(lambda)*diff_spherical[2],
                                 std::cos(t)*diff_spherical[0] + std::sin(t)*diff_spherical[2]};

        if (withRotation) {

            constexpr double we = 2*M_PI/(24*60*60) * (1.+1./365.2425); //rotation rate of the earth

            diff[0] += we*we*ecefPos[0];
            diff[1] += we*we*ecefPos[1];
        }

        //invert the signs, as the accelerometer will feel it is accelerating away from earth
        for (int i = 0; i < 3; i++) {
            diff[i] = -diff[i];
        }

        return diff;
    }

    T evaluateGravityPotential(std::array<T, 3> const& ecefPos) {

        T r = std::sqrt(ecefPos[0]*ecefPos[0] + ecefPos[1]*ecefPos[1] + ecefPos[2]*ecefPos[2]);
        T theta = std::atan2(std::sqrt(ecefPos[0]*ecefPos[0] + ecefPos[1]*ecefPos[1]), ecefPos[2]);
        T lambda = std::atan2(ecefPos[1], ecefPos[0]);

        LegendreFunctionSphericalHarmonicsStableCachedEvaluator<T> evaluator(_max_l, _max_m, theta);

        T V = 0; //V

        int maxCachedScaleId = 0;
        std::vector<T> cachedScales(_max_l+1);
        cachedScales[0] = 1;

        T radius_scale = _a/r;

        T Gscale = _GM/r;

        for (CoeffLine const& coeffs : _coefficients) {

            if (maxCachedScaleId < coeffs.l) {
                for (int i = maxCachedScaleId + 1; i <= coeffs.l; i++) {
                    cachedScales[i] = radius_scale*cachedScales[i-1];
                }
                maxCachedScaleId = coeffs.l;
            }

            T P = evaluator(coeffs.l, coeffs.m);
            T ml = coeffs.m*lambda;
            T s = cachedScales[coeffs.l];

            V += Gscale * s*P*(coeffs.C*cos(ml) + coeffs.S*sin(ml));
        }

        return V;
    }

protected:

    void cacheLegendreFunctionsDegree() {
        _max_l = 0;
        _max_m = 0;

        for (int i = 0; i < _coefficients.size(); i++) {
            _max_l = std::max(_coefficients[i].l, _max_l);
            _max_m = std::max(_coefficients[i].m, _max_m);
        }
    }

    T _a;
    T _GM;
    int _max_l;
    int _max_m;
    std::vector<CoeffLine> _coefficients;

};

} // namespace Geo
} // namespace StereoVisionApp

#endif // EARTHGRAVITATIONMODEL_H
