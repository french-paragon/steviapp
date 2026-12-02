#ifndef SPARSEMATCHINGPIPELINE_H
#define SPARSEMATCHINGPIPELINE_H

#include <MultidimArrays/MultidimArrays.h>

#include <QString>
#include <QTextStream>
#include <vector>
#include <algorithm>
#include <variant>

#include <StereoVision/sparseMatching/cornerDetectors.h>
#include <StereoVision/sparseMatching/nonLocalMaximumPointSelection.h>
#include <StereoVision/sparseMatching/pointsDescriptors.h>
#include <StereoVision/sparseMatching/pointsOrientation.h>

#include <StereoVision/correlation/matching_costs.h>

#include <StereoVision/optimization/assignement_problems.h>
#include <StereoVision/optimization/generic_ransac.h>

#include <StereoVision/geometry/alignement.h>

#include <StereoVision/interpolation/downsampling.h>

#include "../datablocks/genericcorrespondences.h"

#include "../utils/statusoptionalreturn.h"

namespace StereoVisionApp {

template<typename T>
class SparseMatchingPipeline {
public:

    using ComputeT = T;

    enum Steps {
        Initialized = 0, //ready to run, nothing has been processed yet
        CornersDetected = 1,
        CornersMatched = 2,
        CornersRefined = 3,
        InliersFiltered = 4
    };

    virtual ~SparseMatchingPipeline() {

    }

    /*!
     * \brief setupPipeline setup the matching pipeline
     * \param img1Data the data for the first image
     * \param img2Data the data for the second image
     * \param img1Scales the scaling levels for the first image
     * \param img2Scales the scaling levels for the second image
     *
     * Setup the pipeline with the image data and expecting scaling comparisons.
     * The scaling are expressed with levels, with level 0 is full resolution, level 1 1/2 resolution, level 2 is 1/4 resolution and level n is 1/2^n resolution.
     * The scaling factors are the desired scaling to compared against, i.e. img1Scales and img2Scales
     * should have the same number of elements and resolutions at the same index are compared against one another.
     * As an example, giving scales {1, 1, 2} and {1, 2, 2} will compare image 1 at full resolution against image 2 at full resolution,
     * image 1 at full resolution against image 2 at half resolution and image 1 at half resolution against image 2 at half resolution.
     */
    template <int nDim>
    bool setupPipeline(Multidim::Array<T,nDim> const& img1Data, Multidim::Array<T,nDim> const& img2Data,
                       std::vector<int> const& img1Scales = {0}, std::vector<int> const& img2Scales = {0}) {
        return setupMaskPipeline(img1Data, Multidim::Array<bool,2>(),
                                 img2Data, Multidim::Array<bool,2>(),
                                 img1Scales, img2Scales);
    }

    template <int nDim>
    bool setupMaskPipeline(Multidim::Array<T,nDim> const& img1Data, Multidim::Array<bool,2> const& mask1,
                           Multidim::Array<T,nDim> const& img2Data, Multidim::Array<bool,2> const& mask2,
                           std::vector<int> const& img1Scales = {0}, std::vector<int> const& img2Scales = {0}) {

        static_assert(nDim == 2 or nDim == 3, "only grayscale or colored images are supported");

        _lastErrorMessage.clear();
        _currentStep = Initialized;

        _scaleComparisons.clear();
        _cornersIm1PerScales.clear();
        _cornersIm2PerScales.clear();

        _img1Views.clear();
        _img2Views.clear();

        _corners1.clear();
        _corners2.clear();

        _assignements.clear();
        _inliers.clear();

        if (img1Data.empty() or img2Data.empty()) {
            _lastErrorMessage = "Misconfigured images, empty data";
            return false;
        }

        if (img1Scales.empty() or img2Scales.empty()) {
            _lastErrorMessage = "Misconfigured images scales";
            return false;
        }

        if (img1Scales.size() != img2Scales.size()) {
            _lastErrorMessage = "Misconfigured images scales";
            return false;
        }

        int nScalesLevel1 = 1;
        int nScalesLevel2 = 1;

        for (int level : img1Scales) {
            nScalesLevel1 = std::max(level+1,nScalesLevel1);
        }

        for (int level : img2Scales) {
            nScalesLevel2 = std::max(level+1,nScalesLevel2);
        }

        _img1Views.resize(nScalesLevel1);
        _img2Views.resize(nScalesLevel2);

        std::set<std::array<int,2>> scalesPairs;
        for (int i = 0; i < img1Scales.size(); i++) {
            if (img1Scales[i] < 0 or img2Scales[i] < 0) {
                _lastErrorMessage = "Misconfigured images scales";
                return false;
            }
            scalesPairs.insert({img1Scales[i],img2Scales[i]});
        }

        for (std::array<int,2> const& pair : scalesPairs) {
            _scaleComparisons.push_back(pair);
        }

        _cornersIm1PerScales = std::vector<int>(_scaleComparisons.size());
        _cornersIm2PerScales = std::vector<int>(_scaleComparisons.size());

        for (int & nCorner: _cornersIm1PerScales) {
            nCorner = 0;
        }

        for (int & nCorner: _cornersIm2PerScales) {
            nCorner = 0;
        }

        constexpr bool manageMemory = false;

        _img1Views = std::vector<Multidim::Array<T,3>>(nScalesLevel1);
        _img2Views = std::vector<Multidim::Array<T,3>>(nScalesLevel2);

        _img1Masks = std::vector<Multidim::Array<bool,2>>(nScalesLevel1);
        _img2Masks = std::vector<Multidim::Array<bool,2>>(nScalesLevel2);

        if constexpr (nDim == 2) {
            typename Multidim::Array<T,3, Multidim::ConstView>::ShapeBlock img1Shape{img1Data.shape()[0], img1Data.shape()[1], 1};
            typename Multidim::Array<T,3, Multidim::ConstView>::ShapeBlock img1Strides{img1Data.strides()[0], img1Data.strides()[1], 1};

            T* dataPtr1 = &(const_cast<Multidim::Array<T,2>*>(&img1Data)->atUnchecked(0,0));
            _img1Views[0] = Multidim::Array<T,3>(dataPtr1, img1Shape, img1Strides, manageMemory);

            typename Multidim::Array<T,3, Multidim::ConstView>::ShapeBlock img2Shape{img2Data.shape()[0], img2Data.shape()[1], 1};
            typename Multidim::Array<T,3, Multidim::ConstView>::ShapeBlock img2Strides{img2Data.strides()[0], img2Data.strides()[1], 1};

            T* dataPtr2 = &(const_cast<Multidim::Array<T,2>*>(&img2Data)->atUnchecked(0,0));
            _img2Views[0] = Multidim::Array<T,3>(dataPtr2, img2Shape, img2Strides, manageMemory);
        }

        if constexpr (nDim == 3) {

            T* dataPtr1 = &(const_cast<Multidim::Array<T,3>*>(&img1Data)->atUnchecked(0,0,0));
            _img1Views[0] = Multidim::Array<T,3>(dataPtr1, img1Data.shape(), img1Data.strides(), manageMemory);

            T* dataPtr2 = &(const_cast<Multidim::Array<T,3>*>(&img2Data)->atUnchecked(0,0,0));
            _img2Views[0] = Multidim::Array<T,3>(dataPtr2, img2Data.shape(), img2Data.strides(), manageMemory);
        }

        _img1Masks[0] = Multidim::Array<bool,2>();
        _img2Masks[0] = Multidim::Array<bool,2>();

        if (!mask1.empty()) {
            _img1Masks[0] = mask1;
        }

        if (!mask2.empty()) {
            _img2Masks[0] = mask2;
        }

        //build the multi scale view
        StereoVision::Interpolation::DownSampleWindows downSamplingWindow(2);

        using Tin = T;
        using Tout = T;

        for (int i = 1; i < nScalesLevel1; i++) {
            _img1Views[i] = StereoVision::Interpolation::averagePoolingDownsample<Tin,Tout>(_img1Views[i-1], downSamplingWindow);
            _img1Masks[i] = StereoVision::Interpolation::maxPoolingDownsample<bool,bool>(_img1Masks[i-1], downSamplingWindow);
        }

        for (int i = 1; i < nScalesLevel2; i++) {
            _img2Views[i] = StereoVision::Interpolation::averagePoolingDownsample<Tin,Tout>(_img2Views[i-1], downSamplingWindow);
            _img2Masks[i] = StereoVision::Interpolation::maxPoolingDownsample<bool,bool>(_img2Masks[i-1], downSamplingWindow);
        }

        return true;
    }

    bool detectCorners() {
        _lastErrorMessage = "unknown error in detect corners step";

        if (_currentStep != Initialized) {
            if (_currentStep >= CornersDetected) {
                return true; //corners already detected;
            } else { //should not occur
                _lastErrorMessage = "";
                return false;
            }
        }

        bool ok = detectCornersImpl();

        if (!ok) {
            return false;
        }
        _lastErrorMessage.clear();

        _currentStep = CornersDetected;
        return true;
    }
    bool matchCorners() {

        _lastErrorMessage = "unknown error in match corners step";

        if (_currentStep != CornersDetected) {
            if (_currentStep >= CornersMatched) {
                return true; //corners already matched;
            } else {
                _lastErrorMessage = "matchCorners called at wrong step in sparse matching pipeline";
                return false;
            }
        }

        bool ok = matchCornersImpl();

        if (!ok) {
            return false;
        }
        _lastErrorMessage.clear();

        _currentStep = CornersMatched;
        return true;

    }
    bool refineMatchedCorners() {

        _lastErrorMessage = "unknown error in refine matched corners step";

        if (_currentStep != CornersMatched) {
            if (_currentStep >= CornersRefined) {
                return true; //corners already matched;
            } else {
                _lastErrorMessage = "refineMatchedCorners called at wrong step in sparse matching pipeline";
                return false;
            }
        }

        bool ok = refineMatchedCornersImpl();

        if (!ok) {
            return false;
        }
        _lastErrorMessage.clear();

        _currentStep = CornersRefined;
        return true;
    }
    bool filterInliers() {

        _lastErrorMessage = "unknown error in filter inliers step";

        if (_currentStep != CornersRefined) {
            if (_currentStep >= InliersFiltered) {
                return true; //should not happed;
            } else {
                _lastErrorMessage = "filterInliers called at wrong step in sparse matching pipeline";
                return false;
            }
        }

        bool ok = filterInliersImpl();

        if (!ok) {
            return false;
        }
        _lastErrorMessage.clear();

        _currentStep = InliersFiltered;
        return true;

    }

    bool runNextSteps() {
        bool ok = true;

        if (_currentStep < CornersDetected) {
            ok = detectCorners();
            if (!ok) {
                return false;
            }
            return true;
        }

        if (_currentStep < CornersMatched) {
            ok = matchCorners();
            if (!ok) {
                return false;
            }
            return true;
        }

        if (_currentStep < CornersRefined) {
            ok = refineMatchedCorners();
            if (!ok) {
                return false;
            }
            return true;
        }

        if (_currentStep < InliersFiltered) {
            ok = filterInliers();
            if (!ok) {
                return false;
            }
            return true;
        }

        return true;
    }

    bool runAllSteps(bool verbose = false) {
        bool ok = true;

        QTextStream out(stdout);

        if (verbose) {
            out << "Start sparse matching pipeline! " << Qt::endl;
        }

        if (_currentStep < CornersDetected) {
            ok = detectCorners();
            if (!ok) {
                return false;
            }
        }

        if (verbose) {
            out << "Finised corner detection step !" << "\n" <<
                "\tDetected " << _corners1.size() << " corners in image 1 and " << _corners2.size() << " corners in image 2!" << Qt::endl;
        }

        if (_currentStep < CornersMatched) {
            ok = matchCorners();
            if (!ok) {
                return false;
            }
        }

        if (verbose) {
            out << "Finised corner matching step !" << "\n" <<
                "\tMatched " << _assignements.size() << " corners pairs!" << Qt::endl;
        }

        if (_currentStep < CornersRefined) {
            ok = refineMatchedCorners();
            if (!ok) {
                return false;
            }
        }

        if (verbose) {
            out << "Finised matching refinement step !" << Qt::endl;
        }

        if (_currentStep < InliersFiltered) {
            ok = filterInliers();
            if (!ok) {
                return false;
            }
        }

        if (verbose) {
            out << "Finised inlier detection step !" << "\n" <<
                "\tSelected " << _inliers.size() << " corners pairs!" << Qt::endl;
        }


        return true;
    }

    inline QString lastErrorMessage() const {
        return _lastErrorMessage;
    }

    std::vector<std::array<float, 2>> const& corners1() const { return _corners1; }
    std::vector<std::array<float, 2>> const& corners2() const { return _corners2; }

    std::vector<std::array<int,2>> const& assignements() const { return _assignements; }
    std::vector<int> const& inliers() const { return _inliers; }

    std::pair<std::vector<std::array<float, 2>>,std::vector<std::array<float, 2>>> filteredCorners() const {
        std::vector<std::array<float, 2>> uvs1(_inliers.size());
        std::vector<std::array<float, 2>> uvs2(_inliers.size());

        for (int i = 0; i < _inliers.size(); i++) {

            std::array<int,2> const& assignement = _assignements[_inliers[i]];

            int f1_idx = assignement[0];
            int f2_idx = assignement[1];

            if (f1_idx >= (int) _corners1.size()) {
                continue;
            }

            if (f2_idx >= (int) _corners2.size()) {
                continue;
            }

            auto& f1 = _corners1[f1_idx];
            auto& f2 = _corners2[f2_idx];

            float u1 = f1[0];
            float v1 = f1[1];

            float u2 = f2[0];
            float v2 = f2[1];

            uvs1[i] = {u1,v1};
            uvs2[i] = {u2,v2};

        }

        return std::make_pair(uvs1, uvs2);
    }

    template<typename OStreamT>
    OStreamT& writeMatchingResultsToStream(OStreamT & stream) {
        std::set<int> inliersFilter(_inliers.begin(), _inliers.end());
        std::vector<int> matchIdCorners1(_corners1.size());
        std::vector<int> matchIdCorners2(_corners2.size());

        std::fill(matchIdCorners1.begin(), matchIdCorners1.end(), -1);
        std::fill(matchIdCorners2.begin(), matchIdCorners2.end(), -1);

        for (int i = 0; i < _assignements.size(); i++) {
            std::array<int,2> const& assignement = _assignements[i];
            matchIdCorners1[assignement[0]] = i;
            matchIdCorners2[assignement[1]] = i;
        }

        for (int i = 0; i < _corners1.size(); i++) {
            stream << "1 " <<  _corners1[i][0] << ' ' << _corners1[i][1] << ' ' << matchIdCorners1[i] << ' ' << (inliersFilter.count(matchIdCorners1[i]) > 0 ? 1 : 0) << '\n';
        }

        for (int i = 0; i < _corners2.size(); i++) {
            stream << "2 " << _corners2[i][0] << ' ' << _corners2[i][1] << ' ' << matchIdCorners2[i] << ' ' << (inliersFilter.count(matchIdCorners1[i]) > 0 ? 1 : 0) << '\n';
        }

        return stream;
    }

protected:

    virtual bool detectCornersImpl() = 0;
    virtual bool matchCornersImpl() = 0;
    virtual bool refineMatchedCornersImpl() = 0;
    virtual bool filterInliersImpl() = 0;

    inline static int scalingFromLevel(int level) {
        return 1 << level;
    }

    std::vector<std::array<int, 2>> _scaleComparisons;
    std::vector<int> _cornersIm1PerScales;
    std::vector<int> _cornersIm2PerScales;

    std::vector<std::array<float, 2>> _corners1;
    std::vector<std::array<float, 2>> _corners2;

    std::vector<std::array<int,2>> _assignements;
    std::vector<int> _inliers;

    Steps _currentStep;

    QString _lastErrorMessage;

    std::vector<Multidim::Array<T,3>> _img1Views;
    std::vector<Multidim::Array<T,3>> _img2Views;

    std::vector<Multidim::Array<bool,2>> _img1Masks;
    std::vector<Multidim::Array<bool,2>> _img2Masks;

};

/*!
 * \brief The ModularSparseMatchingPipeline class represent a full sparse matching pipeline made up of modules (strategy pattern).
 *
 * The class is mostly an holder for different expected modules.
 *
 * The first module, CornerModuleT, will provide a set of detected corner/points of interest. This one is mandatory.
 * The second module, MatcherModuleT, will match the points between both images. It is mandatory.
 * The third module, RefineModuleT, will try to refine the coordinated of joint corners, trying to improve their alignment.
 * The last module, InlierModuleT, will filter out outlier matches, e.g. using some form of ransac
 *
 * The pipeline is constructed using the different modules and then setup with images. It only keeps reference to the images
 * data so the original image data should be kept in memory for the whole processing pipeline.
 */
template<typename T,
         typename CornerModuleT,
         typename MatcherModuleT,
         typename RefineModuleT,
         typename InlierModuleT>
class ModularSparseMatchingPipeline : public SparseMatchingPipeline<T> {

public:

    using CallBack = std::function<void(ModularSparseMatchingPipeline&)>;

    ModularSparseMatchingPipeline(CornerModuleT* cornerModule,
                                  MatcherModuleT* matcherModule,
                                  RefineModuleT* refineModule,
                                  InlierModuleT* inlierModule) :
        _cornerModule(cornerModule),
        _matcherModule(matcherModule),
        _refineModule(refineModule),
        _inlierModule(inlierModule)
    {

    }

    virtual ~ModularSparseMatchingPipeline() {

        if (_cornerModule != nullptr) {
            delete _cornerModule;
        }

        if (_matcherModule != nullptr) {
            delete _matcherModule;
        }

        if (_refineModule != nullptr) {
            delete _refineModule;
        }

        if (_inlierModule != nullptr) {
            delete _inlierModule;
        }

    }

    inline CornerModuleT* cornerModule() {
        return _cornerModule;
    }

    inline MatcherModuleT* matcherModule() {
        return _matcherModule;
    }

    inline RefineModuleT* refineModule() {
        return _refineModule;
    }

    inline InlierModuleT* inlierModule() {
        return _inlierModule;
    }

    inline CornerModuleT* takeCornerModule() {
        CornerModuleT* ret = _cornerModule;
        _cornerModule = nullptr;
        return ret;
    }

    inline MatcherModuleT* takeMatcherModule() {
        InlierModuleT* ret = _matcherModule;
        _matcherModule = nullptr;
        return ret;
    }

    inline RefineModuleT* takeRefineModule() {
        RefineModuleT* ret = _refineModule;
        _refineModule = nullptr;
        return ret;
    }

    inline InlierModuleT* takeInlierModule() {
        InlierModuleT* ret = _inlierModule;
        _inlierModule = nullptr;
        return ret;
    }

    void setCornerModule(CornerModuleT* newCornerModule) {
        if (_cornerModule != nullptr) {
            delete _cornerModule;
        }
        _cornerModule = newCornerModule;
    }

    void setMatcherModule(MatcherModuleT* newMatcherModule) {
        if (_matcherModule != nullptr) {
            delete _matcherModule;
        }
        _matcherModule = newMatcherModule;
    }

    void setRefineModule(RefineModuleT* newRefineModule) {
        if (_refineModule != nullptr) {
            delete _refineModule;
        }
        _refineModule = newRefineModule;
    }

    void setInlierModule(InlierModuleT* newInlierModule) {
        if (_inlierModule != nullptr) {
            delete _inlierModule;
        }
        _inlierModule = newInlierModule;
    }

    void registerBeforeImageCornersCallback(CallBack const& callback) {
        _imagesCornersAboutToStartCallbacks.push_back(callback);
    }

    void clearBeforeImageCornersCallbacks() {
        _imagesCornersAboutToStartCallbacks.clear();
    }

    void registerAfterImageCornersCallback(CallBack const& callback) {
        _imagesCornersDetectedCallbacks.push_back(callback);
    }

    void clearAfterImageCornersCallbacks() {
        _imagesCornersDetectedCallbacks.clear();
    }

    void registerBeforeMatchingCallback(CallBack const& callback) {
        _matchingAboutToStartCallbacks.push_back(callback);
    }

    void clearBeforeMatchingCallbacks() {
        _matchingAboutToStartCallbacks.clear();
    }

    void registerAfterMatchingCallback(CallBack const& callback) {
        _matchingEndedCallbacks.push_back(callback);
    }

    void clearAfterMatchingCallbacks() {
        _matchingEndedCallbacks.clear();
    }

    void registerBeforeRefineCallback(CallBack const& callback) {
        _refineAboutToStartCallbacks.push_back(callback);
    }

    void clearBeforeRefineCallbacks() {
        _refineAboutToStartCallbacks.clear();
    }

    void registerAfterRefineCallback(CallBack const& callback) {
        _refineEndedCallbacks.push_back(callback);
    }

    void clearAfterRefineCallbacks() {
        _refineEndedCallbacks.clear();
    }

    void registerBeforeInliersCallback(CallBack const& callback) {
        _inliersAboutToStartCallbacks.push_back(callback);
    }

    void clearBeforeInliersCallbacks() {
        _inliersAboutToStartCallbacks.clear();
    }

    void registerAfterInliersCallback(CallBack const& callback) {
        _inliersEndedCallbacks.push_back(callback);
    }

    void clearAfterInliersCallbacks() {
        _inliersEndedCallbacks.clear();
    }

protected:

    bool detectCornersImpl() override {

        for (CallBack const& callback : _imagesCornersAboutToStartCallbacks) {
            callback(*this);
        }

        SparseMatchingPipeline<T>::_corners1 = std::vector<std::array<float, 2>>();
        SparseMatchingPipeline<T>::_corners2 = std::vector<std::array<float, 2>>();

        for (int i = 0; i < SparseMatchingPipeline<T>::_scaleComparisons.size(); i++) {

            std::array<int,2> const& scaleLevel = SparseMatchingPipeline<T>::_scaleComparisons[i];

            int scale1 = SparseMatchingPipeline<T>::scalingFromLevel(scaleLevel[0]);
            int scale2 = SparseMatchingPipeline<T>::scalingFromLevel(scaleLevel[1]);

            auto& img1 = SparseMatchingPipeline<T>::_img1Views[scaleLevel[0]];
            auto& img2 = SparseMatchingPipeline<T>::_img2Views[scaleLevel[1]];

            auto& mask1 = SparseMatchingPipeline<T>::_img1Masks[scaleLevel[0]];
            auto& mask2 = SparseMatchingPipeline<T>::_img2Masks[scaleLevel[1]];

            std::vector<std::array<float, 2>> corners1 = _cornerModule->detectCorners(img1, mask1);
            std::vector<std::array<float, 2>> corners2 = _cornerModule->detectCorners(img2, mask2);

            SparseMatchingPipeline<T>::_cornersIm1PerScales[i] = corners1.size();
            SparseMatchingPipeline<T>::_cornersIm2PerScales[i] = corners2.size();

            for (int i = 0; i < corners1.size(); i++) {
                std::array<float, 2> corner = corners1[i];
                corner[0] *= scale1;
                corner[1] *= scale1;
                SparseMatchingPipeline<T>::_corners1.push_back(corner);
            }

            for (int i = 0; i < corners2.size(); i++) {
                std::array<float, 2> corner = corners2[i];
                corner[0] *= scale2;
                corner[1] *= scale2;
                SparseMatchingPipeline<T>::_corners2.push_back(corner);
            }
        }

        for (CallBack const& callback : _imagesCornersDetectedCallbacks) {
            callback(*this);
        }

        return true;
    }
    bool matchCornersImpl() override {

        for (CallBack const& callback : _matchingAboutToStartCallbacks) {
            callback(*this);
        }

        SparseMatchingPipeline<T>::_assignements = std::vector<std::array<int,2>>();

        for (int i = 0; i < SparseMatchingPipeline<T>::_scaleComparisons.size(); i++) {

            std::array<int,2> const& scaleLevel = SparseMatchingPipeline<T>::_scaleComparisons[i];

            std::vector<std::array<int,2>> assignements =
                _matcherModule->matchCorners(
                SparseMatchingPipeline<T>::_img1Views[scaleLevel[0]],
                SparseMatchingPipeline<T>::_corners1,
                SparseMatchingPipeline<T>::_img2Views[scaleLevel[1]],
                SparseMatchingPipeline<T>::_corners2);

            int idxDelta = SparseMatchingPipeline<T>::_assignements.size(); //original size

            for (int i = 0; i < assignements.size(); i++) {
                std::array<int,2> assignement = assignements[i];
                assignement[0] += idxDelta;
                assignement[1] += idxDelta;
                SparseMatchingPipeline<T>::_assignements.push_back(assignement);
            }

        }

        for (CallBack const& callback : _matchingEndedCallbacks) {
            callback(*this);
        }

        return true;
    }
    bool refineMatchedCornersImpl() override {
        if (_refineModule == nullptr) {
            return true; //refine module is not mandatory
        }

        for (CallBack const& callback : _refineAboutToStartCallbacks) {
            callback(*this);
        }

        bool ok =
            _refineModule->refineMatchedPositions(
            SparseMatchingPipeline<T>::_assignements,
            SparseMatchingPipeline<T>::_img1Views,
            SparseMatchingPipeline<T>::_cornersIm1PerScales,
            SparseMatchingPipeline<T>::_corners1,
            SparseMatchingPipeline<T>::_img2Views,
            SparseMatchingPipeline<T>::_cornersIm1PerScales,
            SparseMatchingPipeline<T>::_corners2);

        for (CallBack const& callback : _refineEndedCallbacks) {
            callback(*this);
        }

        return ok;
    }
    bool filterInliersImpl() override {

        for (CallBack const& callback : _inliersAboutToStartCallbacks) {
            callback(*this);
        }

        SparseMatchingPipeline<T>::_inliers =
            _inlierModule->getInliers(
            SparseMatchingPipeline<T>::_assignements,
            SparseMatchingPipeline<T>::_img1Views,
            SparseMatchingPipeline<T>::_cornersIm1PerScales,
            SparseMatchingPipeline<T>::_corners1,
            SparseMatchingPipeline<T>::_img2Views,
            SparseMatchingPipeline<T>::_cornersIm1PerScales,
            SparseMatchingPipeline<T>::_corners2);

        for (CallBack const& callback : _inliersEndedCallbacks) {
            callback(*this);
        }

        return true;
    }

    CornerModuleT* _cornerModule;
    MatcherModuleT* _matcherModule;
    RefineModuleT* _refineModule;
    InlierModuleT* _inlierModule;

    QVector<CallBack> _imagesCornersAboutToStartCallbacks;
    QVector<CallBack> _imagesCornersDetectedCallbacks;
    QVector<CallBack> _matchingAboutToStartCallbacks;
    QVector<CallBack> _matchingEndedCallbacks;
    QVector<CallBack> _refineAboutToStartCallbacks;
    QVector<CallBack> _refineEndedCallbacks;
    QVector<CallBack> _inliersAboutToStartCallbacks;
    QVector<CallBack> _inliersEndedCallbacks;
};

template<typename T>
class IdentityRefineInlierModule {
public:
    bool refineMatchedPositions(std::vector<std::array<int,2>> const& assignement,
                                Multidim::Array<T,3, Multidim::ConstView> const& imgData1,
                                std::vector<std::array<float, 2>> & corners1,
                                Multidim::Array<T,3, Multidim::ConstView> const& imgData2,
                                std::vector<std::array<float, 2>> & corners2) {
        Q_UNUSED(assignement);
        Q_UNUSED(imgData1);
        Q_UNUSED(corners1);
        Q_UNUSED(imgData2);
        Q_UNUSED(corners2);
        return true;
    }
    std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                Multidim::Array<T,3, Multidim::ConstView> const& imgData1,
                                std::vector<std::array<float, 2>> & corners1,
                                Multidim::Array<T,3, Multidim::ConstView> const& imgData2,
                                std::vector<std::array<float, 2>> & corners2) {
        Q_UNUSED(imgData1);
        Q_UNUSED(corners1);
        Q_UNUSED(imgData2);
        Q_UNUSED(corners2);

        std::vector<int> ret(assignement.size());
        for (int i = 0; i < assignement.size(); i++) {
            ret[i] = i;
        }

        return ret;
    }
};

template<typename T>
class GenericCornerDetectorModule { //class used for polymorphic modules
public:

    virtual ~GenericCornerDetectorModule() {

    }

    virtual std::vector<std::array<float, 2>> detectCorners(Multidim::Array<T,3, Multidim::ConstView> const& img,
                                                            Multidim::Array<bool,2, Multidim::ConstView> const& mask = Multidim::Array<bool,2, Multidim::ConstView>()) = 0;
};

template<typename T>
class HarrisCornerDetectorModule : public GenericCornerDetectorModule<T> {
public:

    static constexpr int batchDim = 2;

    HarrisCornerDetectorModule(int lowPassRadius, int nonMaximumSuppressionRadius, int maxNCorners) :
        _lpRadius(lowPassRadius),
        _nonMaxSupprRadius(nonMaximumSuppressionRadius),
        _maxNCorners(maxNCorners)
    {

    }

    std::vector<std::array<float, 2>> detectCorners(Multidim::Array<T,3, Multidim::ConstView> const& img,
                                                    Multidim::Array<bool,2, Multidim::ConstView> const& mask) override {

        Multidim::Array<T, 2> scoreData = StereoVision::SparseMatching::windowedHarrisCornerScore(img, _lpRadius, 0, batchDim);

        T unmaskedVal = -1;
        T threshold = 0;

        std::vector<std::array<float, 2>> corners =
            StereoVision::SparseMatching::nonLocalMaximumPointSelection(Multidim::Array<T, 2, Multidim::ConstView>(scoreData),
                                                      mask,
                                                      _nonMaxSupprRadius,
                                                      threshold,
                                                      _maxNCorners);

        return corners;
    }

    inline void setLowPassRadius(int lpRadius) {
        _lpRadius = lpRadius;
    }

    inline void setNonMaxSupprRadius(int radius) {
        _nonMaxSupprRadius = radius;
    }

    inline void setMaxNCorners(int nCorners) {
        _maxNCorners = nCorners;
    }

protected:

    int _lpRadius;
    int _nonMaxSupprRadius;
    int _maxNCorners;
};

template<typename T>
class GenericCornerMatchModule {
public:

    virtual ~GenericCornerMatchModule() {

    }

    virtual std::vector<std::array<int,2>> matchCorners(
            Multidim::Array<T,3, Multidim::ConstView> const& img1,
            std::vector<std::array<float, 2>> const& corners1,
            Multidim::Array<T,3, Multidim::ConstView> const& img2,
            std::vector<std::array<float, 2>> const& corners2) = 0;
};

template<typename T>
struct CircularFFTAmplitudeDescriptor {
    using FFTDescr = StereoVision::SparseMatching::CircularFFTFeatureInfos<8,16,32>;

    template<int nDims, Multidim::ArrayDataAccessConstness constNess>
    inline static std::vector<StereoVision::SparseMatching::pointFeatures<2, std::vector<float>>> buildFeatures
        (
        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> const& coords,
        Multidim::Array<T, nDims, constNess> const& img,
        int featureAxis = 2) {

        std::vector<float> radiuses = {2,4,8};
        return StereoVision::SparseMatching::CircularFFTAmplitudeDescriptors<FFTDescr>(coords, img, radiuses, featureAxis);
    }
};

template<typename T, typename FeatureT = CircularFFTAmplitudeDescriptor<T>>
class TemplatedCostCornerMatchModule : public GenericCornerMatchModule<T> {

public:

    static constexpr int batchDim = 2;

    TemplatedCostCornerMatchModule() {

    }

    static float computeMatchingCost(Multidim::Array<T,3, Multidim::ConstView> const& img1,
                                     std::array<float, 2> const& corner1,
                                     Multidim::Array<T,3, Multidim::ConstView> const& img2,
                                     std::array<float, 2> const& corner2) {

        std::array<int, 2> integralCorner1{static_cast<int>(std::round(corner1[0])),static_cast<int>(std::round(corner1[1]))};
        std::array<int, 2> integralCorner2{static_cast<int>(std::round(corner2[0])),static_cast<int>(std::round(corner2[1]))};

        std::array<float, 2> dummy{0,0};

        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented1 =
            {StereoVision::SparseMatching::orientedCoordinate<2>{integralCorner1,dummy}};
        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented2 =
            {StereoVision::SparseMatching::orientedCoordinate<2>{integralCorner2,dummy}};

        auto features1 = FeatureT::buildFeatures(oriented1, img1, batchDim);
        auto features2 = FeatureT::buildFeatures(oriented2, img2, batchDim);

        return StereoVision::Correlation::SumAbsDiff(features1[0].features, features2[0].features);
    }

};

/*!
 * \brief The HungarianCornerMatchModule class match the corners using an optimal assignement algorithm, trying to minimze cost, while never matching a corner more than once.
 */
template<typename T, typename FeatureT = CircularFFTAmplitudeDescriptor<T>>
class HungarianCornerMatchModule : public TemplatedCostCornerMatchModule<T, FeatureT> {
public:

    HungarianCornerMatchModule(int patchRadius, int nSamples) :
        _patchRadius(patchRadius),
        _nSamples(nSamples)
    {

    }

    virtual std::vector<std::array<int,2>> matchCorners(
        Multidim::Array<T,3, Multidim::ConstView> const& img1,
        std::vector<std::array<float, 2>> const& corners1,
        Multidim::Array<T,3, Multidim::ConstView> const& img2,
        std::vector<std::array<float, 2>> const& corners2) override {



        std::vector<std::array<int, 2>> integral_corners1(corners1.size());
        std::vector<std::array<int, 2>> integral_corners2(corners2.size());

        for (size_t i = 0; i < corners1.size(); i++) {
            std::array<float, 2> pt = corners1[i];
            integral_corners1[i] = std::array<int, 2>{static_cast<int>(std::round(pt[0])), static_cast<int>(std::round(pt[1]))};
        }

        for (size_t i = 0; i < corners2.size(); i++) {
            std::array<float, 2> pt = corners2[i];
            integral_corners2[i] = std::array<int, 2>{static_cast<int>(std::round(pt[0])), static_cast<int>(std::round(pt[1]))};
        }

        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented1 =
            StereoVision::SparseMatching::intensityOrientedCoordinates<true>(integral_corners1, img1, _patchRadius, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);
        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented2 =
            StereoVision::SparseMatching::intensityOrientedCoordinates<true>(integral_corners2, img2, _patchRadius, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);

        constexpr int nDim = 3;

        /*auto patchCoords = StereoVision::SparseMatching::generateUniformRadialSampleCoordinatesWithFeaturesDim<nDim,batchDim>(_patchRadius, _nSamples, shape[batchDim]);

        auto features1 = StereoVision::SparseMatching::OrientedWhitenedPixelsDescriptor(oriented1, img1, patchCoords, batchDim);
        auto features2 = StereoVision::SparseMatching::OrientedWhitenedPixelsDescriptor(oriented2, img2, patchCoords, batchDim);*/

        auto features1 = FeatureT::buildFeatures(oriented1, img1, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);
        auto features2 = FeatureT::buildFeatures(oriented2, img2, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);

        int n = features1.size();
        int m = features2.size();

        Eigen::MatrixXf costs;
        costs.resize(n, m);

        std::vector<float> bestCosts(n);

        for (int i = 0; i < n; i++) {
            for (int j = 0; j < m; j++) {
                costs(i,j) = StereoVision::Correlation::SumAbsDiff(features1[i].features, features2[j].features);
                if (j == 0) {
                    bestCosts[i] = costs(i,j);
                } else {
                    bestCosts[i] = std::min(bestCosts[i],costs(i,j));
                }
            }
        }

        auto targetIt = bestCosts.begin();
        std::advance(targetIt, bestCosts.size()/2);
        std::nth_element(bestCosts.begin(), targetIt, bestCosts.end());

        float maxNonAssignementCost = *targetIt;
        maxNonAssignementCost *= 1.5;

        Eigen::MatrixXf extendedCosts = StereoVision::Optimization::extendCostForNBestCosts(costs,3);

        extendedCosts = StereoVision::Optimization::setConstantMaxNonAssignementCost(extendedCosts, maxNonAssignementCost);

        std::vector<std::array<int,2>> assignements = StereoVision::Optimization::optimalAssignement(extendedCosts);

        std::vector<std::array<int,2>> ret;
        ret.reserve(assignements.size());

        for (std::array<int,2> const& proposal : assignements) {

            if (proposal[0] < 0 or proposal[0] >= corners1.size()) {
                continue;
            }

            if (proposal[1] < 0 or proposal[1] >= corners2.size()) {
                continue;
            }

            ret.push_back(proposal);
        }

        std::sort(ret.begin(), ret.end(), [&costs] (std::array<int,2> const& match1, std::array<int,2> const& match2) {
            return costs(match1[0],match1[1]) < costs(match2[0],match2[1]);
        });

        return ret;
    }

    void setPatchRadius(int radius) {
        _patchRadius = radius;
    }

protected:

    int _patchRadius;
    int _nSamples;
};


/*!
 * \brief The BestNCornerMatchModule class match the best N candidate match to a point x, if x is also in the N best match of the candidate.
 */
template<typename T, typename FeatureT = CircularFFTAmplitudeDescriptor<T>>
class BestNCornerMatchModule : public TemplatedCostCornerMatchModule<T, FeatureT> {
public:

    BestNCornerMatchModule(int nMatches,
                           float maxRatio2Best = 1.1) :
        _nMatches(nMatches),
        _maxRatio2Best(maxRatio2Best)
    {
        _patchRadius = 3;
    }

    virtual std::vector<std::array<int,2>> matchCorners(
        Multidim::Array<T,3, Multidim::ConstView> const& img1,
        std::vector<std::array<float, 2>> const& corners1,
        Multidim::Array<T,3, Multidim::ConstView> const& img2,
        std::vector<std::array<float, 2>> const& corners2) override {



        std::vector<std::array<int, 2>> integral_corners1(corners1.size());
        std::vector<std::array<int, 2>> integral_corners2(corners2.size());

        for (size_t i = 0; i < corners1.size(); i++) {
            std::array<float, 2> pt = corners1[i];
            integral_corners1[i] = std::array<int, 2>{static_cast<int>(std::round(pt[0])), static_cast<int>(std::round(pt[1]))};
        }

        for (size_t i = 0; i < corners2.size(); i++) {
            std::array<float, 2> pt = corners2[i];
            integral_corners2[i] = std::array<int, 2>{static_cast<int>(std::round(pt[0])), static_cast<int>(std::round(pt[1]))};
        }

        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented1 =
            StereoVision::SparseMatching::intensityOrientedCoordinates<true>(integral_corners1, img1, _patchRadius, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);
        std::vector<StereoVision::SparseMatching::orientedCoordinate<2>> oriented2 =
            StereoVision::SparseMatching::intensityOrientedCoordinates<true>(integral_corners2, img2, _patchRadius, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);

        auto features1 = FeatureT::buildFeatures(oriented1, img1, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);
        auto features2 = FeatureT::buildFeatures(oriented2, img2, TemplatedCostCornerMatchModule<T, FeatureT>::batchDim);

        int n = features1.size();
        int m = features2.size();

        Eigen::MatrixXf costs;
        costs.resize(n, m);

        for (int i = 0; i < n; i++) {
            for (int j = 0; j < m; j++) {
                costs(i,j) = StereoVision::Correlation::SumAbsDiff(features1[i].features, features2[j].features);
            }
        }

        std::vector<std::vector<int>> bestsInRow(n);
        std::vector<std::set<int>> bestsInCol(m);

        for (int i = 0; i < n; i++) {
            std::vector<int> idxs(m);
            for (int k = 0; k < m; k++) {
                idxs[k] = k;
            }

            std::sort(idxs.begin(), idxs.end(), [&costs, i] (int j1, int j2) {
                return costs(i,j1) < costs(i,j2);
            });

            int lastAcceptable = 0;

            int maxIdx = std::min<int>(idxs.size(), _nMatches);

            float bestCost = costs(i,idxs[0]);

            for (int k = 1; k < maxIdx; k++) {
                if (costs(i,idxs[k]) > _maxRatio2Best*bestCost) {
                    break;
                }
                lastAcceptable = k;
            }

            bestsInRow[i] = std::vector<int>(&idxs[0],&idxs[lastAcceptable+1]);
        }

        for (int j = 0; j < m; j++) {
            std::vector<int> idxs(n);
            for (int k = 0; k < n; k++) {
                idxs[k] = k;
            }

            std::sort(idxs.begin(), idxs.end(), [&costs, j] (int i1, int i2) {
                return costs(i1,j) < costs(i2,j);
            });

            int lastAcceptable = 0;

            int maxIdx = std::min<int>(idxs.size(), _nMatches);

            float bestCost = costs(idxs[0],j);

            for (int k = 1; k < maxIdx; k++) {
                if (costs(idxs[k],j) > _maxRatio2Best*bestCost) {
                    break;
                }
                lastAcceptable = k;
            }

            bestsInCol[j] = std::set<int>(&idxs[0],&idxs[lastAcceptable+1]);
        }

        std::vector<std::array<int,2>> ret;
        ret.reserve(std::min(n*_nMatches,m*_nMatches));

        for (int i = 0; i < n; i++) {
            for (int j : bestsInRow[i]) { //for the j in the best cost set for the current i
                if (bestsInCol[j].count(i) > 0) { //if the current i is also in the se of best costs for the j
                    ret.push_back({i,j}); //add the pair as a match.
                }
            }
        }

        //sort the matches from best to worse
        std::sort(ret.begin(), ret.end(), [&costs] (std::array<int,2> const& match1, std::array<int,2> const& match2) {
            return costs(match1[0],match1[1]) < costs(match2[0],match2[1]);
        });

        return ret;
    }

    void setPatchRadius(int radius) {
        _patchRadius = radius;
    }

    void setNMatches(int n) {
        _nMatches = n;
    }

protected:

    int _patchRadius;
    int _nMatches;
    float _maxRatio2Best;
};

template<typename T>
class GenericTiePointsRenfinementModule {
public:

    virtual ~GenericTiePointsRenfinementModule() {

    }

    virtual bool refineMatchedPositions(std::vector<std::array<int,2>> const& assignement,
                                        std::vector<Multidim::Array<T,3>> const& imgsData1,
                                        std::vector<int> const& cornersPerScalesIm1,
                                        std::vector<std::array<float, 2>> & corners1,
                                        std::vector<Multidim::Array<T,3>> const& imgsData2,
                                        std::vector<int> const& cornersPerScalesIm2,
                                        std::vector<std::array<float, 2>> & corners2) = 0;

};

template<typename T>
class GenericInlinerSelectionModule {
public:

    virtual ~GenericInlinerSelectionModule() {

    }

    virtual std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                        std::vector<Multidim::Array<T,3>> const& imgsData1,
                                        std::vector<int> const& cornersPerScalesIm1,
                                        std::vector<std::array<float, 2>> & corners1,
                                        std::vector<Multidim::Array<T,3>> const& imgsData2,
                                        std::vector<int> const& cornersPerScalesIm2,
                                        std::vector<std::array<float, 2>> & corners2) = 0;
};

template<typename T>
class RansacEpipolarInlinerSelectionModule : public GenericInlinerSelectionModule<T> {
public:

    RansacEpipolarInlinerSelectionModule(int nRansacIterations, float threshold = 0.02) :
        _nIterations(nRansacIterations),
        _threshold(threshold)
    {

    }

    std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                std::vector<Multidim::Array<T,3>> const& imgsData1,
                                std::vector<int> const& cornersPerScalesIm1,
                                std::vector<std::array<float, 2>> & corners1,
                                std::vector<Multidim::Array<T,3>> const& imgsData2,
                                std::vector<int> const& cornersPerScalesIm2,
                                std::vector<std::array<float, 2>> & corners2) {

        if (imgsData1.empty()) {
            return std::vector<int>();
        }

        if (imgsData2.empty()) {
            return std::vector<int>();
        }

        int s1 = std::min(imgsData1[0].shape()[0], imgsData1[0].shape()[1]);
        int s2 = std::min(imgsData2[0].shape()[0], imgsData2[0].shape()[1]);

        if (assignement.size() < 8) { //too small to run ransac
            std::vector<int> ret(assignement.size());
            for (int i = 0; i < ret.size(); i++) {
                ret[i] = i;
            }

            return ret;
        }

        using Measure = std::array<float,4>; //points pair [x1, y1, x2, y2];

        struct Model {
            Model() {
                FundamentalMatrix = Eigen::Matrix3f::Identity();
            }
            Model(std::vector<Measure> const& observations) {

                using PointsArrayT = Eigen::Array<float, 2, Eigen::Dynamic>;

                PointsArrayT pts1;
                PointsArrayT pts2;

                pts1.resize(2, observations.size());
                pts2.resize(2, observations.size());

                for (int i = 0; i < observations.size(); i++) {

                    Measure const& observation = observations[i];

                    float const& x1 = observation[0];
                    float const& y1 = observation[1];

                    float const& x2 = observation[2];
                    float const& y2 = observation[3];

                    pts1(0,i) = x1;
                    pts1(1,i) = y1;

                    pts2(0,i) = x2;
                    pts2(1,i) = y2;

                }

                FundamentalMatrix = StereoVision::Geometry::estimateEssentialMatrix(pts1, pts2);

            }

            float error(Measure const& observation) {

                float const& x1 = observation[0];
                float const& y1 = observation[1];

                float const& x2 = observation[2];
                float const& y2 = observation[3];

                Eigen::Vector3f line = FundamentalMatrix*Eigen::Vector3f(x2,y2,1);
                float res = std::fabs(Eigen::Vector3f(x1,y1,1).dot(line))/std::sqrt(line.x()*line.x() + line.y()*line.y()); //distance to the epipolar line
                return std::fabs(res);
            }

            Eigen::Matrix3f FundamentalMatrix;
        };

        std::vector<Measure> observations(assignement.size());

        for (int i = 0; i < assignement.size(); i++) {

            int corner1Id = assignement[i][0];
            int corner2Id = assignement[i][1];

            observations[i][0] = corners1[corner1Id][0]/s1;
            observations[i][1] = corners1[corner1Id][1]/s1;

            observations[i][2] = corners2[corner2Id][0]/s2;
            observations[i][3] = corners2[corner2Id][1]/s2;
        }

        constexpr int minObs = 8;

        StereoVision::Optimization::GenericRansac<Measure, Model> ransac(observations, minObs, _threshold);

        ransac.ransacIterations(_nIterations);

        std::vector<int> ret;
        ret.reserve(corners1.size());

        for (int i = 0; i < corners1.size(); i++) {
            if (ransac.currentInliers()[i]) {
                ret.push_back(i);
            }
        }

        return ret;

    }

    void setNIterations(int nIterations) {
        _nIterations = nIterations;
    }

    void setThreshold(float threshold) {
        _threshold = threshold;
    }

protected:

    int _nIterations;
    float _threshold;
};

template<typename T>
class RansacPerspectiveInlinerSelectionModule : public GenericInlinerSelectionModule<T> {
public:

    RansacPerspectiveInlinerSelectionModule(int nRansacIterations,
                                            bool enableMultiThresholding = false,
                                            float threshold = 10,
                                            float subthreshold = 5) :
        _nIterations(nRansacIterations),
        _multiThresholdingEnabled(enableMultiThresholding),
        _threshold(threshold),
        _sub_threshold(subthreshold)
    {

    }

    RansacPerspectiveInlinerSelectionModule(int nRansacIterations,
                                            float threshold,
                                            float subthreshold = 5) :
        RansacPerspectiveInlinerSelectionModule(nRansacIterations, false, threshold, subthreshold)
    {

    }

    std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                std::vector<Multidim::Array<T,3>> const& imgsData1,
                                std::vector<int> const& cornersPerScalesIm1,
                                std::vector<std::array<float, 2>> & corners1,
                                std::vector<Multidim::Array<T,3>> const& imgsData2,
                                std::vector<int> const& cornersPerScalesIm2,
                                std::vector<std::array<float, 2>> & corners2) {

        if (imgsData1.empty()) {
            return std::vector<int>();
        }

        if (imgsData2.empty()) {
            return std::vector<int>();
        }

        if (assignement.size() < 4) { //too small to run ransac
            std::vector<int> ret(assignement.size());
            for (int i = 0; i < ret.size(); i++) {
                ret[i] = i;
            }

            return ret;
        }

        using Measure = std::array<float,4>; //points pair [x1, y1, x2, y2];

        struct Model {
            Model() {
                PerspectiveWarpMatrix = Eigen::Matrix3f::Identity();
            }
            Model(std::vector<Measure> const& observations) {

                using PointsArrayT = Eigen::Array<float, 2, Eigen::Dynamic>;

                PointsArrayT pts1;
                PointsArrayT pts2;

                pts1.resize(2, observations.size());
                pts2.resize(2, observations.size());

                for (int i = 0; i < observations.size(); i++) {

                    Measure const& observation = observations[i];

                    float const& x1 = observation[0];
                    float const& y1 = observation[1];

                    float const& x2 = observation[2];
                    float const& y2 = observation[3];

                    pts1(0,i) = x1;
                    pts1(1,i) = y1;

                    pts2(0,i) = x2;
                    pts2(1,i) = y2;

                }

                PerspectiveWarpMatrix = StereoVision::Geometry::estimatePerspectiveTransformMatrix(pts1, pts2);

            }

            float error(Measure const& observation) {

                float const& x1 = observation[0];
                float const& y1 = observation[1];

                float const& x2 = observation[2];
                float const& y2 = observation[3];

                Eigen::Vector3f reprojected = PerspectiveWarpMatrix*Eigen::Vector3f(x1,y1,1);
                float dx = reprojected.x()/reprojected.z() - x2;
                float dy = reprojected.y()/reprojected.z() - y2;
                float res = std::sqrt(dx*dx + dy*dy); //distance to the original point
                return res;
            }

            Eigen::Matrix3f PerspectiveWarpMatrix;
        };

        std::vector<Measure> observations(assignement.size());

        for (int i = 0; i < assignement.size(); i++) {

            int corner1Id = assignement[i][0];
            int corner2Id = assignement[i][1];

            observations[i][0] = corners1[corner1Id][0];
            observations[i][1] = corners1[corner1Id][1];

            observations[i][2] = corners2[corner2Id][0];
            observations[i][3] = corners2[corner2Id][1];
        }

        using Sampler = StereoVision::Optimization::FullyPrioritizedRansacSamplingStrategy;

        constexpr int minObs = 4;

        std::vector<int> order(observations.size());

        for (int i = 0; i < observations.size(); i++) {
            order[i] = i; //samples are assumed to be sorted from smallest cost to highest cost by the matching module
        }

        StereoVision::Optimization::GenericRansac<Measure, Model, Sampler> ransac(observations, Sampler(order), minObs, _threshold);

        ransac.ransacIterations(_nIterations);

        std::vector<int> ret;
        ret.reserve(assignement.size());

        for (int i = 0; i < assignement.size(); i++) {
            if (ransac.currentInliers()[i]) {
                ret.push_back(i);
            }
        }

        if (_multiThresholdingEnabled) {

            constexpr int nNearest = minObs+3;

            std::vector<int> prev = std::move(ret);
            ret = std::vector<int>();
            ret.reserve(prev.size());

            for (int id : prev) {

                int corner1Id = assignement[id][0];
                int corner2Id = assignement[id][1];

                float ptIm1U = corners1[corner1Id][0];
                float ptIm1V = corners1[corner1Id][1];

                float ptIm2U = corners2[corner2Id][0];
                float ptIm2V = corners2[corner2Id][1];

                std::array<int, nNearest> nearestId;
                std::array<float, nNearest> nearestDistance;

                for (int i = 0; i < nNearest; i++) {
                    nearestId[i] = -1;
                    nearestDistance[i] = std::numeric_limits<float>::infinity();
                }

                for (int oId : prev) {
                    if (oId == id) {
                        continue;
                    }
                    int corner1Id = assignement[oId][0];

                    float pt2Im1U = corners1[corner1Id][0];
                    float pt2Im1V = corners1[corner1Id][1];

                    float dU = pt2Im1U - ptIm1U;
                    float dV = pt2Im1V - ptIm1V;

                    int cid = oId;
                    float d = dU*dU + dV*dV;

                    for (int i = 0; i < nNearest; i++) {
                        if (d <= nearestDistance[i]) {
                            int tmpId = nearestId[i];
                            float tmpD = nearestDistance[i];
                            nearestId[i] = cid;
                            nearestDistance[i] = d;
                            cid = tmpId;
                            d = tmpD;
                        }
                    }

                }

                Measure point;
                std::vector<Measure> neighboors(nNearest);

                point[0] = ptIm1U;
                point[1] = ptIm1V;

                point[2] = ptIm2U;
                point[3] = ptIm2V;

                for (int i = 0; i < nNearest; i++) {

                    int ptid = nearestId[i];

                    int corner1Id = assignement[ptid][0];
                    int corner2Id = assignement[ptid][1];

                    neighboors[i][0] = corners1[corner1Id][0];
                    neighboors[i][1] = corners1[corner1Id][1];

                    neighboors[i][2] = corners2[corner2Id][0];
                    neighboors[i][3] = corners2[corner2Id][1];

                }

                Model model(neighboors);
                float error = model.error(point);

                if (error <= _sub_threshold) {
                    ret.push_back(id);
                }

            }
        }

        return ret;

    }

    void setNIterations(int nIterations) {
        _nIterations = nIterations;
    }

    void setThreshold(float threshold) {
        _threshold = threshold;
    }

    void setSubThreshold(float threshold) {
        _sub_threshold = threshold;
    }

    void enableSubThresholding(bool enabled) {
        _multiThresholdingEnabled = enabled;
    }

protected:

    int _nIterations;
    bool _multiThresholdingEnabled;
    float _threshold;
    float _sub_threshold;
};

template<typename T>
using GenericModularSparseMatchingPipeline =
    ModularSparseMatchingPipeline<T, GenericCornerDetectorModule<T>, GenericCornerMatchModule<T>, GenericTiePointsRenfinementModule<T>, GenericInlinerSelectionModule<T>>;

class HeadlessSparseMatchingPipelineInterface : public QObject {
    Q_OBJECT
public:

    static const char* INTERFACE_NAME;

    explicit HeadlessSparseMatchingPipelineInterface(QObject* parent);
    ~HeadlessSparseMatchingPipelineInterface();

    struct ImageDataHolder {
        ~ImageDataHolder();
        QString name;
        Multidim::Array<float, 3> imgData;
        Correspondences::UVMatchBuilder* matchBuilder;
    };

    using GenericPipeleinePtr = std::variant<GenericModularSparseMatchingPipeline<float>*,
                                             GenericModularSparseMatchingPipeline<double>*,
                                             SparseMatchingPipeline<float>*,
                                             SparseMatchingPipeline<double>*>;

    template<typename PipelineT>
    void setPipeline(PipelineT* pipeline) {
        std::visit([] (auto* ptr) {
            if (ptr != nullptr) {
                delete ptr;
            }
        }, _current_pipeline);
        _current_pipeline = pipeline;
    }

    /*!
     * \brief configureImageData configure image data for the matching pipeline.
     * \param name the name to register the image with.
     * \param data The image data.
     * \param matchBuilder a match builder to use to write correspondances sets to the project, the interface will take ownership of them and take care to delete them.
     *
     * Call this function twice to configure both images, if you call it more than twice, the oldest image will be replaced.
     */
    void configureImageData(QString const& name, Multidim::Array<float, 3> && data, Correspondences::UVMatchBuilder* matchBuilder);

    StatusOptionalReturn<void> runAll(bool verbose);
    StatusOptionalReturn<void> writeCorrespondanceSet(bool verbose);

    template<typename T>
    StatusOptionalReturn<void> setCornerModule(GenericCornerDetectorModule<T>* newCornerModule) {
        if (!std::holds_alternative<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)) {
            return StatusOptionalReturn<void>::error("No generic pipeline matching expected module type!");
        }

        std::get<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)->setCornerModule(newCornerModule);
        return StatusOptionalReturn<void>();
    }

    template<typename T>
    StatusOptionalReturn<void> setMatcherModule(GenericCornerMatchModule<T>* newMatcherModule) {
        if (!std::holds_alternative<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)) {
            return StatusOptionalReturn<void>::error("No generic pipeline matching expected module type!");
        }

        std::get<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)->setMatcherModule(newMatcherModule);
        return StatusOptionalReturn<void>();
    }

    template<typename T>
    StatusOptionalReturn<void> setRefineModule(GenericTiePointsRenfinementModule<T>* newRefineModule) {
        if (!std::holds_alternative<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)) {
            return StatusOptionalReturn<void>::error("No generic pipeline matching expected module type!");
        }

        std::get<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)->setRefineModule(newRefineModule);
        return StatusOptionalReturn<void>();
    }

    template<typename T>
    StatusOptionalReturn<void> setInlierModule(GenericInlinerSelectionModule<T>* newInlierModule) {
        if (!std::holds_alternative<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)) {
            return StatusOptionalReturn<void>::error("No generic pipeline matching expected module type!");
        }

        std::get<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)->setInlierModule(newInlierModule);
        return StatusOptionalReturn<void>();
    }

    inline bool hasModularPipelineConfigured() const {

        return std::visit([] (auto* ptr) {
            if (ptr != nullptr) {
                return GenericPipelineInfos::isModular(ptr);
            }
            return false;
        }, _current_pipeline);
    }

    template<typename T>
    inline bool hasTypedModularPipelineConfigured() const {
        if (!std::holds_alternative<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline)) {
            return false;
        }
        if (std::get<GenericModularSparseMatchingPipeline<T>*>(_current_pipeline) == nullptr) {
            return false;
        }
        return true;
    }

    template<typename OStreamT>
    StatusOptionalReturn<void> writeMatchingResultsToStream(OStreamT & stream) {
        return std::visit([this, &stream] (auto* ptr) {
            if (ptr == nullptr) {
                return StatusOptionalReturn<void>::error("Matching pipeline not set");
            }

            stream << "Set " << qPrintable(_img_1_holder.name) << ' ' << qPrintable(_img_2_holder.name) << '\n';
            ptr->writeMatchingResultsToStream(stream);
            stream << "\n\n";

            return StatusOptionalReturn<void>();

        }, _current_pipeline);
    }

    inline QString const& getImageName(int idx) {
        if (idx % 2 == 0) {
            return _img_1_holder.name;
        } else {
            return _img_2_holder.name;
        }
    }

    inline Multidim::Array<float, 3> const& getImageData(int idx) {
        if (idx % 2 == 0) {
            return _img_1_holder.imgData;
        } else {
            return _img_2_holder.imgData;
        }
    }

    inline std::pair<std::vector<std::array<float, 2>>, std::vector<std::array<float, 2>>> filteredCorners() {
        return std::visit([] (auto* ptr) {
            if (ptr == nullptr) {
                return std::pair<std::vector<std::array<float, 2>>, std::vector<std::array<float, 2>>>();
            }
            return ptr->filteredCorners();
        }, _current_pipeline);
    }

protected:

    struct GenericPipelineInfos {
        template<typename T>
        static bool isModular(T* pipeline) {
            return false;
        }
        template<typename T>
        static bool isModular(GenericModularSparseMatchingPipeline<T>* pipeline) {
            return true;
        }
    };

    ImageDataHolder* _nextFrame;

    ImageDataHolder _img_1_holder;
    ImageDataHolder _img_2_holder;

    GenericPipeleinePtr _current_pipeline;
};

} // namespace StereoVisionApp

#endif // SPARSEMATCHINGPIPELINE_H
