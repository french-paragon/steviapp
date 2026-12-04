#ifndef STEREOVISIONAPP_CORNERMATCHINGTESTEDITOR_H
#define STEREOVISIONAPP_CORNERMATCHINGTESTEDITOR_H

#include "./editor.h"

#include "../datablocks/genericcorrespondences.h"

#include "../vision/sparseMatchingPipeline.h"

#include <MultidimArrays/MultidimArrays.h>
#include <StereoVision/gui/arraydisplayadapter.h>

#include <QComboBox>

class QSpinBox;
class QDoubleSpinBox;
class QPushButton;
class QVBoxLayout;

namespace StereoVisionApp {

class ImageWidget;
class LabelledPointsOverlay;
class PolygonOverlay;

class CornerMatchingEditorAreaOfInterestDrawingTool;

/*!
 * \brief The CornerMatchingEditor class is meant to do sparse matching of features between rasters.
 */
class CornerMatchingEditor : public Editor
{
    Q_OBJECT
public:

    enum InliersFilteringMethods {
        epipolarRansac = 0,
        perspectiveRansac = 1
    };

    using MatchBuilder = Correspondences::UVMatchBuilder;

    using ComputeType = float;

    class GenericConfigurableCornerDetectionModule {
    public:
        virtual ~GenericConfigurableCornerDetectionModule() {

        }

        virtual std::vector<std::array<float, 2>> detectCorners(Multidim::Array<ComputeType,3, Multidim::ConstView> const& img,
                                                                Multidim::Array<bool,2, Multidim::ConstView> const& mask) = 0;
        virtual QWidget* getConfigurationWidget(QWidget* parent) = 0;
    };

    template <typename BaseDetector>
    class ConfigurableCornerDetectionModule : public GenericConfigurableCornerDetectionModule, public BaseDetector {
    public:
        template<typename ... T>
        ConfigurableCornerDetectionModule(T ... args) :
            BaseDetector(args...)
        {

        }
        virtual std::vector<std::array<float, 2>> detectCorners(Multidim::Array<ComputeType,3, Multidim::ConstView> const& img,
                                                                Multidim::Array<bool,2, Multidim::ConstView> const& mask) override {
            return BaseDetector::detectCorners(img, mask);
        }
    };

    class GenericConfigurableInlierSelectionModule {
    public:
        virtual ~GenericConfigurableInlierSelectionModule() {

        }

        virtual std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                            std::vector<Multidim::Array<ComputeType,3>> const& imgsData1,
                                            std::vector<int> const& cornersPerScalesIm1,
                                            std::vector<std::array<float, 2>> & corners1,
                                            std::vector<Multidim::Array<ComputeType,3>> const& imgsData2,
                                            std::vector<int> const& cornersPerScalesIm2,
                                            std::vector<std::array<float, 2>> & corners2) = 0;
        virtual QWidget* getConfigurationWidget(QWidget* parent) = 0;
    };

    template <typename BaseSelector>
    class ConfigurableInlierSelectionModule : public GenericConfigurableInlierSelectionModule, public BaseSelector {
    public:
        template<typename ... T>
        ConfigurableInlierSelectionModule(T ... args) :
            BaseSelector(args...)
        {

        }
        virtual std::vector<int> getInliers(std::vector<std::array<int,2>> const& assignement,
                                            std::vector<Multidim::Array<ComputeType,3>> const& imgsData1,
                                            std::vector<int> const& cornersPerScalesIm1,
                                            std::vector<std::array<float, 2>> & corners1,
                                            std::vector<Multidim::Array<ComputeType,3>> const& imgsData2,
                                            std::vector<int> const& cornersPerScalesIm2,
                                            std::vector<std::array<float, 2>> & corners2) {
            return BaseSelector::getInliers(assignement,
                                            imgsData1, cornersPerScalesIm1, corners1,
                                            imgsData2, cornersPerScalesIm2, corners2);
        }
    };

    using MatchingPipeline = ModularSparseMatchingPipeline<ComputeType,
                                                           GenericConfigurableCornerDetectionModule,
                                                           GenericCornerMatchModule<float>,
                                                           GenericTiePointsRenfinementModule<float>,
                                                           GenericConfigurableInlierSelectionModule>;

    CornerMatchingEditor(QWidget* parent = nullptr);
    ~CornerMatchingEditor();

    template<typename T>
    void addImageData(QString const& name,
                      T && imgData,
                      MatchBuilder* matchBuilder,
                      float blackLevel,
                      float whiteLevel) {
        addMaskedImageData(name, imgData, Multidim::Array<bool, 2>(), matchBuilder, blackLevel, whiteLevel);
    }

    template<typename T, typename M>
    void addMaskedImageData(QString const& name,
                      T && imgData,
                      M && mask,
                      MatchBuilder* matchBuilder,
                      float blackLevel,
                      float whiteLevel) {
        static_assert(std::is_same_v<std::remove_cv_t<std::remove_reference_t<T>>,Multidim::Array<float, 3>>, "Image data must be a raster array");
        static_assert(std::is_same_v<std::remove_cv_t<std::remove_reference_t<M>>,Multidim::Array<bool, 2>>, "Image mask must be a boolean array");

        ImageDataHolder* dataHolder = new ImageDataHolder();
        dataHolder->name = name;
        dataHolder->imgData = std::forward<T>(imgData); //perfect forwarding
        dataHolder->base_mask = std::forward<M>(mask); //perfect forwarding
        dataHolder->matchBuilder = matchBuilder;
        dataHolder->blackLevel = blackLevel;
        dataHolder->whiteLevel = whiteLevel;

        _availableImgsData.push_back(dataHolder);

        _leftImageSelector->addItem(name);
        _rightImageSelector->addItem(name);

        if (_nextSideToAddToIsRight) {
            _rightImageSelector->setCurrentIndex(_rightImageSelector->count()-1);
        } else {
            _leftImageSelector->setCurrentIndex(_leftImageSelector->count()-1);
        }

        _nextSideToAddToIsRight = !_nextSideToAddToIsRight;

        commitImageSelection();
    }

protected:

    void commitImageSelection();

    void setImageData(Multidim::Array<float, 3> const& imgData1, float bL1, float wL1,
                      Multidim::Array<float, 3> const& imgData2, float bL2, float wL2);
    //Move variant, that might be usefull
    void setImageData(Multidim::Array<float, 3> && imgData1, float bL1, float wL1,
                      Multidim::Array<float, 3> && imgData2, float bL2, float wL2);

    void onPointClicked(int id);

    /*!
     * \brief setMatchBuilders set the match builders for the editor
     * \param matchBuilder1 the match builder for the first image
     * \param matchBuilder2 the match builder for the second image
     */
    void setMatchBuilders(MatchBuilder* matchBuilder1, MatchBuilder* matchBuilder2);

    void clearImageData();

    struct ImageDataHolder {
        ~ImageDataHolder();
        QString name;
        Multidim::Array<float, 3> imgData;
        Multidim::Array<bool, 2> base_mask;
        MatchBuilder* matchBuilder;
        float blackLevel;
        float whiteLevel;
    };

    void setupMatchingPipeline();

    void reconfigureCornerDetectorOptions();
    void reconfigureInlierSelectorOptions();

    void compute();
    void writeCorrespondanceSet();

    void setDisplayAdapter();

    void buildImageViewContextMenu(QPoint const& pos, ImageWidget* imageDisplay);

    void setupAoi(ImageWidget* imageDisplay, PolygonOverlay* aoiOverlay);
    void clearAoi(PolygonOverlay* aoiOverlay);

    struct MaskedImageExtractionData {
        Multidim::Array<float, 3> img;
        Multidim::Array<bool, 2> mask;
        QPointF pointsDelta;
    };

    MaskedImageExtractionData getMatchingDataWithAoi(Multidim::Array<float, 3> const& img,
                                                     Multidim::Array<bool, 2> const& mask,
                                                     QVector<QPointF> const& aoi);

    ImageWidget* _imageDisplay1;
    ImageWidget* _imageDisplay2;

    QVBoxLayout* _cornerOptionsLayout;
    QVBoxLayout* _inlierOptionsLayout;

    QSpinBox* _featurePatchRadius;
    QSpinBox* _nFeatures;

    LabelledPointsOverlay* _pointsOverlay1;
    LabelledPointsOverlay* _pointsOverlay2;

    PolygonOverlay* _aoiOverlay1;
    PolygonOverlay* _aoiOverlay2;

    CornerMatchingEditorAreaOfInterestDrawingTool* _aoiDrawingTool;

    QComboBox* _leftImageSelector;
    QComboBox* _rightImageSelector;

    bool _nextSideToAddToIsRight;
    QVector<ImageDataHolder*> _availableImgsData;

    ImageDataHolder* _imgHolder1;
    ImageDataHolder* _imgHolder2;

    Multidim::Array<float, 3> _imgData1;
    Multidim::Array<float, 3> _imgData2;


    QPointF _img1PtDelta;
    QPointF _img2PtDelta;
    MatchBuilder* _matchBuilder1;
    MatchBuilder* _matchBuilder2;

    MatchingPipeline* _matchingPipeline;

    StereoVision::Gui::ArrayDisplayAdapter<float>* _imageViewAdapter1;
    StereoVision::Gui::ArrayDisplayAdapter<float>* _imageViewAdapter2;

    StereoVision::Gui::GrayscaleArrayDisplayAdapter<float>* _scoreViewAdapter1;
    StereoVision::Gui::GrayscaleArrayDisplayAdapter<float>* _scoreViewAdapter2;

    QPushButton* _saveButton;
};

class CornerMatchingTestEditorFactory : public EditorFactory
{
    Q_OBJECT
public:

    explicit CornerMatchingTestEditorFactory(QObject* parent = nullptr);

    virtual QString TypeDescrName() const;
    virtual QString itemClassName() const;
    virtual Editor* factorizeEditor(QWidget* parent) const;

};


/*!
 * \brief The CornerMatchingEditorAreaOfInterestDrawingTool class serve as a tool to draw an area of interest in the corner matching editor
 */
class CornerMatchingEditorAreaOfInterestDrawingTool : public QObject {
    Q_OBJECT
public:

    CornerMatchingEditorAreaOfInterestDrawingTool(CornerMatchingEditor* parent);

    /*!
     * \brief startDrawing initiate the drawing of the area of interest
     * \param target the image widget where the drawing will be done
     * \param overlay the overlay in charge of drawing the polygon
     *
     * This function will install the tool as an event filter of the widget,
     * it will capture click events (without modifiers) and draw the polygon progresively.
     * Double click cause the loop to be closes, right click cancel the last point.
     *
     * The tool also capture certain key press events, e.g. esc will cancel drawing the
     * area, enter will close the loop and exit the tool.
     */
    void startDrawing(ImageWidget* target, PolygonOverlay* overlay);

protected:

    virtual bool eventFilter(QObject *watched, QEvent *event);

    void cancelAndExit();
    void closeAndExit();
    void addPoint(const QPoint &clickPos);
    void mouseMoved(const QPoint &movePos);

    bool _mouseTrackingPreviousState;
    QVector<QPointF> _previous;
    ImageWidget* _target;
    PolygonOverlay* _overlay;
};

} // namespace StereoVisionApp

#endif // STEREOVISIONAPP_CORNERMATCHINGTESTEDITOR_H
