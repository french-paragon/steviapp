#ifndef LATTICEDECORATOR_H
#define LATTICEDECORATOR_H

#include <MultidimArrays/MultidimArrays.h>
#include <MultidimArrays/MultidimIndexManipulators.h>

#include <ceres/jet.h>
#include <Eigen/Core>

#include <StereoVision/geometry/core.h>
#include <StereoVision/geometry/rotations.h>

#include "../../utils/functional.h"

namespace StereoVisionApp {

template<typename FunctorT, typename LatticeT, int modifiedParamPos, int posParamPos, int modifiedParamNDims, int LatticeParamDim = -1>
class LatticeInterpolatedParameterDelta : private FunctorT {

    static_assert(modifiedParamPos != posParamPos, "Local position and gravity parameters cannot be at the same index");
    static_assert(modifiedParamPos >= 0, "local position parameter index cannot be negative");
    static_assert(posParamPos >= 0, "gravity parameter index cannot be negative");
    static_assert(modifiedParamNDims >= 1, "gravity parameter index cannot be negative");


public:

    static constexpr int Dimensions = LatticeT::Dimensions;
    static constexpr int posDimensions = (modifiedParamNDims == 1) ? LatticeT::Dimensions : LatticeT::Dimensions-1;
    static constexpr int LatticeParamBatchDim = (LatticeParamDim >= 1) ? LatticeParamDim : LatticeT::Dimensions+LatticeParamDim;
    static constexpr int nBatchDims = (modifiedParamNDims == 1) ? 0 : 1;
    static constexpr std::array<int,nBatchDims> latticeSimplexIndexingIgnoredDimensions() {
        if constexpr (nBatchDims == 1) {
            return {LatticeParamBatchDim};
        } else {
            return {};
        }
    }

    template <typename ... P>
    LatticeInterpolatedParameterDelta(LatticeT const& latticeData,
                                      Eigen::Matrix<double,posDimensions,posDimensions> const& lattice2ParamM,
                                      Eigen::Matrix<double,posDimensions,1> const& lattice2ParamV,
                                      std::array<int,posDimensions> refPos,
                                      P... args) : //take the full local2ecef transform to be compatible with other decorator which might need it.
        FunctorT(args...),
        _latticeData(latticeData),
        _lattice2ParamM(lattice2ParamM),
        _lattice2ParamV(lattice2ParamV),
        _refPos(refPos)
    {
    }



    template <typename ... P>
    bool operator()(P ... params) const {

        std::tuple<P...> args(params...);

        using T = std::remove_const_t<
            std::remove_pointer_t<
                std::remove_reference_t<decltype (std::get<0>(args))>
                >>;

        constexpr int maxParamPos = std::max(modifiedParamPos, posParamPos);

        static_assert (sizeof... (params) > maxParamPos, "Not enough arguments provided");

        using V3T = Eigen::Vector<T,3>;

        const T* const pos = std::get<posParamPos>(args);
        const T* const param = std::get<modifiedParamPos>(args);

        T processed_param[modifiedParamNDims];

        Eigen::Matrix<T,posDimensions,1> pos0;
        Eigen::Matrix<T,posDimensions,1> posParamCoord;
        std::array<int, Dimensions> simplexShape;
        std::array<int, posDimensions> pos2simplexIdx;
        for (int i = 0; i < Dimensions; i++) {
            simplexShape[i] = 2;
        }
        for (int i = 0; i < posDimensions; i++) {
            pos0[i] = T(_refPos[i]);
            posParamCoord[i] = pos[i];
            pos2simplexIdx[i] = (i >= LatticeParamBatchDim and nBatchDims > 0) ? i+1 : i;
        }
        Eigen::Matrix<T,posDimensions,1> pos0Coord = _lattice2ParamM.template cast<T>()*pos0 + _lattice2ParamV.template cast<T>();

        //compute linear interpolation weights restricted to a given dimension
        std::array<std::array<T,2>,posDimensions> splitCoefficients;
        for (int i = 0; i < posDimensions; i++) {
            Eigen::Matrix<T,posDimensions,1> pos1 = pos0;
            pos1[i] += 1;
            Eigen::Matrix<T,posDimensions,1> pos1Coord = _lattice2ParamM.template cast<T>()*pos1 + _lattice2ParamV.template cast<T>();

            Eigen::Matrix<T,posDimensions,1> delta = pos1Coord-pos0Coord;
            Eigen::Matrix<T,posDimensions,1> deltaPos = posParamCoord-pos0Coord;

            T w1 = deltaPos.dot(delta)/delta.norm();
            T w0 = 1 - w1;

            splitCoefficients[i] = {w0, w1};
        }

        Multidim::IndexConverter<Dimensions> indexConverter(simplexShape, latticeSimplexIndexingIgnoredDimensions());

        for (int i = 0; i < modifiedParamNDims; i++) {

            T delta = 0;

            for (int fidx = 0; fidx < indexConverter.numberOfPossibleIndices(); fidx++) {
                std::array<int, Dimensions> idx = indexConverter.getIndexFromPseudoFlatId(fidx);
                T w = 1;
                for (int d = 0; d < posDimensions; d++) {
                    w *= splitCoefficients[d][idx[pos2simplexIdx[d]]];
                }

                std::array<int, Dimensions> lidx;

                for (int d = 0; d < posDimensions; d++) {
                    lidx[pos2simplexIdx[d]] = _refPos[d];
                }
                for (int d = 0; d < Dimensions; d++) {
                    lidx[d] += idx[d];
                }
                if (nBatchDims > 0) {
                    lidx[LatticeParamBatchDim] = i;
                }
                delta += w*T(_latticeData.valueOrAlt(lidx, 0));
            }

            processed_param[i] = param[i] + delta;
        }

        auto processedArgs =
            CallFromTuple::insertArgInTuple<modifiedParamPos, const T*>(
                CallFromTuple::removeArgFromTuple<modifiedParamPos>(args), processed_param
                );

        auto variadic_lambda = [this] (auto... params) {
            (void) this;
            return FunctorT::operator()(params...);
        };

        return CallFromTuple::call(variadic_lambda, processedArgs);
    }

protected:

    LatticeT const& _latticeData;
    Eigen::Matrix<double,posDimensions,posDimensions> const& _lattice2ParamM;
    Eigen::Matrix<double,posDimensions,1> const& _lattice2ParamV;
    std::array<int,posDimensions> _refPos;
};

} // namespace StereoVisionApp

#endif // LATTICEDECORATOR_H
