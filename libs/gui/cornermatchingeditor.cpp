#include "cornermatchingeditor.h"

#include <StereoVision/sparseMatching/cornerDetectors.h>
#include <StereoVision/sparseMatching/nonLocalMaximumPointSelection.h>
#include <StereoVision/sparseMatching/pointsDescriptors.h>
#include <StereoVision/sparseMatching/pointsOrientation.h>

#include <StereoVision/correlation/matching_costs.h>

#include <StereoVision/optimization/assignement_problems.h>

#include "imagewidget.h"

#include "gui/imagedisplayoverlays/labelledpointsoverlay.h"
#include "gui/imagedisplayoverlays/polygonoverlay.h"

#include "datablocks/correspondencesset.h"

#include <QVBoxLayout>
#include <QGroupBox>
#include <QFormLayout>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QSet>
#include <QMessageBox>
#include <QCoreApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QMenu>
#include <QAction>

namespace SpaMat = StereoVision::SparseMatching;
namespace Corr = StereoVision::Correlation;
namespace Optm = StereoVision::Optimization;

namespace StereoVisionApp {

using HarrisDetectorBase = CornerMatchingEditor::ConfigurableCornerDetectionModule<HarrisCornerDetectorModule<CornerMatchingEditor::ComputeType>>;
class ConfigurableHarrisCornerDetectorModule : public HarrisDetectorBase
{
    Q_DECLARE_TR_FUNCTIONS(ConfigurableHarrisCornerDetectorModule)
public:
    ConfigurableHarrisCornerDetectorModule(int lowPassRadius = 3, int nonMaximumSuppressionRadius = 3, int maxNCorners = 100) :
        HarrisDetectorBase(lowPassRadius, nonMaximumSuppressionRadius, maxNCorners)
    {

    }
    virtual QWidget* getConfigurationWidget(QWidget* parent) {

        QWidget* configWidget = new QWidget(parent);

        QFormLayout* cornerFormLayout = new QFormLayout(configWidget);

        QSpinBox* lowPassRadius = new QSpinBox(configWidget);
        lowPassRadius->setMinimum(1);
        lowPassRadius->setMaximum(10);
        lowPassRadius->setSuffix("px");

        lowPassRadius->setValue(HarrisDetectorBase::_lpRadius);

        QSpinBox* nonMaximumMaxSuppressionRadius = new QSpinBox(configWidget);
        nonMaximumMaxSuppressionRadius->setMinimum(1);
        nonMaximumMaxSuppressionRadius->setMaximum(25);
        nonMaximumMaxSuppressionRadius->setSuffix("px");

        nonMaximumMaxSuppressionRadius->setValue(HarrisDetectorBase::_nonMaxSupprRadius);

        QSpinBox* nSelected = new QSpinBox(configWidget);
        nSelected->setMinimum(-1);
        nSelected->setMaximum(999999);

        nSelected->setValue(HarrisDetectorBase::_maxNCorners);

        cornerFormLayout->addRow(tr("Low pass radius"), lowPassRadius);
        cornerFormLayout->addRow(tr("Non maximum suppression radius"), nonMaximumMaxSuppressionRadius);
        cornerFormLayout->addRow(tr("Max # selected points"), nSelected);

        QObject::connect(lowPassRadius, qOverload<int>(&QSpinBox::valueChanged), [this] (int radius) {
            setLowPassRadius(radius);
        });

        QObject::connect(nonMaximumMaxSuppressionRadius, qOverload<int>(&QSpinBox::valueChanged), [this] (int radius) {
            setNonMaxSupprRadius(radius);
        });

        QObject::connect(nSelected, qOverload<int>(&QSpinBox::valueChanged), [this] (int nCorners) {
            setMaxNCorners(nCorners);
        });

        return configWidget;

    }

protected:
};

using RansacEpipolarSelectionBase = CornerMatchingEditor::ConfigurableInlierSelectionModule<RansacEpipolarInlinerSelectionModule<CornerMatchingEditor::ComputeType>>;
class ConfigurableRansacEpipolarSelectionModule : public RansacEpipolarSelectionBase {
    Q_DECLARE_TR_FUNCTIONS(ConfigurableRansacEpipolarSelectionModule)
public:
    ConfigurableRansacEpipolarSelectionModule(int nRansacIterations = 200, float threshold = 0.02) :
        RansacEpipolarSelectionBase(nRansacIterations, threshold)
    {

    }
    virtual QWidget* getConfigurationWidget(QWidget* parent) override {

        QWidget* ret = new QWidget(parent);

        QFormLayout* inlierFormLayout = new QFormLayout(ret);

        QSpinBox* nRansacIterationInput = new QSpinBox(ret);
        nRansacIterationInput->setMinimum(1);
        nRansacIterationInput->setMaximum(999999);

        nRansacIterationInput->setValue(RansacEpipolarSelectionBase::_nIterations);

        QDoubleSpinBox* ransacThreshold = new QDoubleSpinBox(ret);
        ransacThreshold->setMinimum(0.0);
        ransacThreshold->setMaximum(999999);

        ransacThreshold->setValue(RansacEpipolarSelectionBase::_threshold);
        ransacThreshold->setSingleStep(0.01);

        inlierFormLayout->addRow(tr("Ransac iterations"), nRansacIterationInput);
        inlierFormLayout->addRow(tr("Ransac threshold"), ransacThreshold);

        QObject::connect(nRansacIterationInput, qOverload<int>(&QSpinBox::valueChanged), [this] (int n) {
            setNIterations(n);
        });

        QObject::connect(ransacThreshold, qOverload<double>(&QDoubleSpinBox::valueChanged), [this] (double threshold) {
            setThreshold(threshold);
        });

        return ret;

    }
};

using RansacPerspectiveSelectionBase = CornerMatchingEditor::ConfigurableInlierSelectionModule<RansacPerspectiveInlinerSelectionModule<CornerMatchingEditor::ComputeType>>;
class ConfigurableRansacPerspectiveSelectionModule : public RansacPerspectiveSelectionBase {
    Q_DECLARE_TR_FUNCTIONS(ConfigurableRansacEpipolarSelectionModule)
public:
    ConfigurableRansacPerspectiveSelectionModule(int nRansacIterations = 200, float threshold = 5) :
        RansacPerspectiveSelectionBase(nRansacIterations, threshold)
    {

    }
    virtual QWidget* getConfigurationWidget(QWidget* parent) override {

        QWidget* ret = new QWidget(parent);

        QFormLayout* inlierFormLayout = new QFormLayout(ret);

        QSpinBox* nRansacIterationInput = new QSpinBox(ret);
        nRansacIterationInput->setMinimum(1);
        nRansacIterationInput->setMaximum(999999);

        nRansacIterationInput->setValue(RansacPerspectiveSelectionBase::_nIterations);

        QDoubleSpinBox* ransacThreshold = new QDoubleSpinBox(ret);
        ransacThreshold->setMinimum(0.0);
        ransacThreshold->setMaximum(999999);

        ransacThreshold->setValue(RansacPerspectiveSelectionBase::_threshold);
        ransacThreshold->setSingleStep(0.5);
        ransacThreshold->setSuffix("px");

        QDoubleSpinBox* ransacSubThreshold = new QDoubleSpinBox(ret);
        ransacSubThreshold->setMinimum(0.0);
        ransacSubThreshold->setMaximum(999999);

        ransacSubThreshold->setValue(RansacPerspectiveSelectionBase::_sub_threshold);
        ransacSubThreshold->setSingleStep(0.5);
        ransacSubThreshold->setSuffix("px");

        QCheckBox* enableSubThresholdingBox = new QCheckBox(ret);
        enableSubThresholdingBox->setTristate(false);

        enableSubThresholdingBox->setChecked(RansacPerspectiveSelectionBase::_multiThresholdingEnabled);

        inlierFormLayout->addRow(tr("Ransac iterations"), nRansacIterationInput);
        inlierFormLayout->addRow(tr("Ransac threshold"), ransacThreshold);
        inlierFormLayout->addRow(tr("Ransac local-threshold"), ransacSubThreshold);
        inlierFormLayout->addRow(tr("Enable local-thresholding"), enableSubThresholdingBox);

        QObject::connect(nRansacIterationInput, qOverload<int>(&QSpinBox::valueChanged), [this] (int n) {
            setNIterations(n);
        });

        QObject::connect(ransacThreshold, qOverload<double>(&QDoubleSpinBox::valueChanged), [this] (double threshold) {
            setThreshold(threshold);
        });

        QObject::connect(ransacSubThreshold, qOverload<double>(&QDoubleSpinBox::valueChanged), [this] (double threshold) {
            setSubThreshold(threshold);
        });

        QObject::connect(enableSubThresholdingBox, &QCheckBox::stateChanged, [this, enableSubThresholdingBox] (int state) {
            enableSubThresholding(enableSubThresholdingBox->isChecked());
        });

        return ret;

    }
};

CornerMatchingEditor::CornerMatchingEditor(QWidget *parent) :
    Editor(parent),
    _nextSideToAddToIsRight(false),
    _matchBuilder1(nullptr),
    _matchBuilder2(nullptr)
{

    QVBoxLayout* verticalLayout = new QVBoxLayout();

    _leftImageSelector = new QComboBox(this);
    _rightImageSelector = new QComboBox(this);

    QHBoxLayout* comboBoxesLayout = new QHBoxLayout();

    connect(_leftImageSelector, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &CornerMatchingEditor::commitImageSelection);
    connect(_rightImageSelector, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &CornerMatchingEditor::commitImageSelection);

    comboBoxesLayout->addWidget(_leftImageSelector);
    comboBoxesLayout->addWidget(_rightImageSelector);

    verticalLayout->addLayout(comboBoxesLayout);

    QHBoxLayout* imagesAlignementLayout = new QHBoxLayout();

    _imageDisplay1 = new ImageWidget(this);
    _imageDisplay2 = new ImageWidget(this);

    _imageViewAdapter1 = new StereoVision::Gui::ArrayDisplayAdapter<float>(&_imgData1, 0, 255, 1, 0, 2, {0,1,2}, this);
    _imageViewAdapter2 = new StereoVision::Gui::ArrayDisplayAdapter<float>(&_imgData2, 0, 255, 1, 0, 2, {0,1,2}, this);

    _pointsOverlay1 = new LabelledPointsOverlay(this);
    _pointsOverlay2 = new LabelledPointsOverlay(this);

    connect(_pointsOverlay1, &LabelledPointsOverlay::activePointChanged, _pointsOverlay2, &LabelledPointsOverlay::setActivePoint);
    connect(_pointsOverlay2, &LabelledPointsOverlay::activePointChanged, _pointsOverlay1, &LabelledPointsOverlay::setActivePoint);

    connect(_pointsOverlay1, &LabelledPointsOverlay::pointClicked, this, &CornerMatchingEditor::onPointClicked);
    connect(_pointsOverlay2, &LabelledPointsOverlay::pointClicked, this, &CornerMatchingEditor::onPointClicked);

    _aoiOverlay1 = new PolygonOverlay(this);
    _aoiOverlay2 = new PolygonOverlay(this);

    _aoiOverlay1->setColor(QColor(255, 120, 10));
    _aoiOverlay2->setColor(QColor(255, 120, 10));

    _aoiOverlay1->setLineWidth(3);
    _aoiOverlay2->setLineWidth(3);

    _imageDisplay1->setImage(_imageViewAdapter1);
    _imageDisplay1->addOverlay(_pointsOverlay1);
    _imageDisplay1->installEventFilter(_pointsOverlay1);
    _imageDisplay1->addOverlay(_aoiOverlay1);

    _imageDisplay2->setImage(_imageViewAdapter2);
    _imageDisplay2->addOverlay(_pointsOverlay2);
    _imageDisplay2->installEventFilter(_pointsOverlay2);
    _imageDisplay2->addOverlay(_aoiOverlay2);

    _imageDisplay1->setSizePolicy(QSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding));
    _imageDisplay2->setSizePolicy(QSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding));

    _imageDisplay1->setContextMenuPolicy(Qt::CustomContextMenu);
    _imageDisplay2->setContextMenuPolicy(Qt::CustomContextMenu);

    connect(_imageDisplay1, &QWidget::customContextMenuRequested, this, [this] (QPoint const& pos) {
        buildImageViewContextMenu(pos, _imageDisplay1);
    });

    connect(_imageDisplay2, &QWidget::customContextMenuRequested, this, [this] (QPoint const& pos) {
        buildImageViewContextMenu(pos, _imageDisplay2);
    });

    imagesAlignementLayout->addWidget(_imageDisplay1);
    imagesAlignementLayout->addWidget(_imageDisplay2);

    _aoiDrawingTool = nullptr;

    verticalLayout->addLayout(imagesAlignementLayout);

    QHBoxLayout* optionsLayout = new QHBoxLayout();

    QGroupBox* cornerOptionsBox = new QGroupBox(this);
    cornerOptionsBox->setTitle(tr("Corner detection options"));

    _cornerOptionsLayout = new QVBoxLayout();

    cornerOptionsBox->setLayout(_cornerOptionsLayout);

    optionsLayout->addWidget(cornerOptionsBox);

    QGroupBox* featureOptionsBox = new QGroupBox(this);
    featureOptionsBox->setTitle(tr("Features matching options"));

    QFormLayout* featureFormLayout = new QFormLayout();

    _featurePatchRadius = new QSpinBox(this);
    _featurePatchRadius->setMinimum(1);
    _featurePatchRadius->setMaximum(99);
    _featurePatchRadius->setSuffix("px");

    _featurePatchRadius->setValue(10);

    _nFeatures = new QSpinBox(this);
    _nFeatures->setMinimum(1);
    _nFeatures->setMaximum(1024);

    _nFeatures->setValue(100);

    featureFormLayout->addRow(tr("Features patch radius"), _featurePatchRadius);
    featureFormLayout->addRow(tr("Features vector size"), _nFeatures);

    featureOptionsBox->setLayout(featureFormLayout);

    optionsLayout->addWidget(featureOptionsBox);

    QGroupBox* inliersOptionsBox = new QGroupBox(this);
    inliersOptionsBox->setTitle(tr("Inliers filtering options"));

    _inlierOptionsLayout = new QVBoxLayout(inliersOptionsBox);

    QComboBox* inlierSelectionMethodBox = new QComboBox(this);

    inlierSelectionMethodBox->addItem(tr("Epipolar Ransac"), static_cast<int>(epipolarRansac));
    inlierSelectionMethodBox->addItem(tr("Perspective Ransac"), static_cast<int>(perspectiveRansac));

    connect(inlierSelectionMethodBox, qOverload<int>(&QComboBox::currentIndexChanged), this, [this, inlierSelectionMethodBox] (int idx) {
        int data = inlierSelectionMethodBox->itemData(idx).toInt();

        switch (data) {
        case epipolarRansac:{
            ConfigurableRansacEpipolarSelectionModule* baseInlierModule = new ConfigurableRansacEpipolarSelectionModule();
            _matchingPipeline->setInlierModule(baseInlierModule);
        }
        break;
        case perspectiveRansac:{
            ConfigurableRansacPerspectiveSelectionModule* baseInlierModule = new ConfigurableRansacPerspectiveSelectionModule();
            _matchingPipeline->setInlierModule(baseInlierModule);
        }
        break;
        }
        reconfigureInlierSelectorOptions();
    });

    _inlierOptionsLayout->addWidget(inlierSelectionMethodBox);

    optionsLayout->addWidget(inliersOptionsBox);

    verticalLayout->addLayout(optionsLayout);

    QHBoxLayout* buttonLayout = new QHBoxLayout();

    QPushButton* computeButton = new QPushButton(this);
    computeButton->setText(tr("Compute"));

    _saveButton = new QPushButton(this);
    _saveButton->setText(tr("Write matches"));

    _saveButton->setEnabled(false);

    connect(computeButton, &QPushButton::clicked, this, &CornerMatchingEditor::compute);
    connect(_saveButton, &QPushButton::clicked, this, &CornerMatchingEditor::writeCorrespondanceSet);

    buttonLayout->addStretch();
    buttonLayout->addWidget(_saveButton);
    buttonLayout->addWidget(computeButton);

    verticalLayout->addLayout(buttonLayout);

    setLayout(verticalLayout);

    //special function to setup matching pipeline, clearner.
    setupMatchingPipeline();

}
CornerMatchingEditor::~CornerMatchingEditor() {

    if (_matchingPipeline != nullptr) {
        delete _matchingPipeline;
    }

    for (ImageDataHolder* imageDataHolder : _availableImgsData) {
        if (imageDataHolder != nullptr) {
            delete imageDataHolder;
        }
    }
}
CornerMatchingEditor::ImageDataHolder::~ImageDataHolder() {
    if (matchBuilder != nullptr) {
        delete matchBuilder;
    }
}

void CornerMatchingEditor::commitImageSelection() {

    int leftIdx = _leftImageSelector->currentIndex();
    int rightIdx = _rightImageSelector->currentIndex();

    if (leftIdx == rightIdx) {
        return;
    }

    if (leftIdx < 0) {
        return;
    }

    if (rightIdx < 0) {
        return;
    }

    auto& leftImgData = _availableImgsData[leftIdx];
    auto& rightImgData = _availableImgsData[rightIdx];

    _imgHolder1 = leftImgData;
    _imgHolder2 = rightImgData;

    setImageData(leftImgData->imgData, leftImgData->blackLevel, leftImgData->whiteLevel,
                 rightImgData->imgData, rightImgData->blackLevel, rightImgData->whiteLevel);
    setMatchBuilders(leftImgData->matchBuilder, rightImgData->matchBuilder);

}

void CornerMatchingEditor::setImageData(Multidim::Array<float, 3> const& imgData1, float bL1, float wL1,
                                            Multidim::Array<float, 3> const& imgData2, float bL2, float wL2) {
    _imgData1 = imgData1;
    _imgData2 = imgData2;

    _pointsOverlay1->setPointSet({});
    _pointsOverlay2->setPointSet({});

    _imageViewAdapter1->setBWLevel(bL1, wL1);
    _imageViewAdapter2->setBWLevel(bL2, wL2);

    _imageViewAdapter1->imageDataUpdated();
    _imageViewAdapter2->imageDataUpdated();

    _imageDisplay1->update();
    _imageDisplay2->update();
}

void CornerMatchingEditor::setImageData(Multidim::Array<float, 3> && imgData1, float bL1, float wL1,
                                            Multidim::Array<float, 3> && imgData2, float bL2, float wL2) {
    _imgData1 = imgData1;
    _imgData2 = imgData2;

    _pointsOverlay1->setPointSet({});
    _pointsOverlay2->setPointSet({});

    _imageViewAdapter1->setBWLevel(bL1, wL1);
    _imageViewAdapter2->setBWLevel(bL2, wL2);

    _imageViewAdapter1->imageDataUpdated();
    _imageViewAdapter2->imageDataUpdated();

    _imageDisplay1->update();
    _imageDisplay2->update();

}

void CornerMatchingEditor::onPointClicked(int id) {

    QTextStream out(stdout);

    if (_matchingPipeline == nullptr) {
        return;
    }

    std::vector<std::array<int,2>> const& assignements = _matchingPipeline->assignements();

    if (id >= assignements.size() or id < 0) {
        return;
    }

    std::array<int,2> const& cornersIdxs = assignements[id];

    std::array<float, 2> const& corner1 = _matchingPipeline->corners1()[cornersIdxs[0]];
    std::array<float, 2> const& corner2 = _matchingPipeline->corners2()[cornersIdxs[1]];


    QString message = QString("Clicked point %1 (corners %2 [%3, %4] and %5 [%6, %7])")
                          .arg(id)
                          .arg(cornersIdxs[0]).arg(corner1[0]).arg(corner1[1])
                          .arg(cornersIdxs[1]).arg(corner2[0]).arg(corner2[1]);

    HungarianCornerMatchModule<float>* matchingModule =
        dynamic_cast<HungarianCornerMatchModule<float>*>(_matchingPipeline->matcherModule()); //should be safe because of vtable

    if (matchingModule == nullptr) {
        out << message << Qt::endl;
        sendStatusMessage(message);
        return;
    }

    float cost = matchingModule->computeMatchingCost(_imgData1, corner1, _imgData2, corner2);

    message += QString(" - matching cost = %1").arg(cost);

    out << message << Qt::endl;
    sendStatusMessage(message);
}

void CornerMatchingEditor::setMatchBuilders(MatchBuilder* matchBuilder1,
                                                MatchBuilder* matchBuilder2) {

    _matchBuilder1 = matchBuilder1;
    _matchBuilder2 = matchBuilder2;
}

void CornerMatchingEditor::clearImageData() {

    _imgData1 = Multidim::Array<float, 3>();
    _imgData2 = Multidim::Array<float, 3>();

    _pointsOverlay1->setPointSet({});
    _pointsOverlay2->setPointSet({});

    _imageDisplay1->update();
    _imageDisplay2->update();
}

void CornerMatchingEditor::setupMatchingPipeline() {

    int lpRadius = 3;
    int nomMaxSupprRadius = 3;
    int nItems = 100;

    int patchRadius = _featurePatchRadius->value();
    int nSamples = _nFeatures->value();

    int nRansacIteration = 200;
    float threshold = 0.1;

    GenericConfigurableCornerDetectionModule* baseCornerDetectionModule = new ConfigurableHarrisCornerDetectorModule(lpRadius, nomMaxSupprRadius, nItems);
    BestNCornerMatchModule<float>* basePointsMatchingModule = new BestNCornerMatchModule<float>(patchRadius, nSamples);
    ConfigurableRansacEpipolarSelectionModule* baseInlierModule = new ConfigurableRansacEpipolarSelectionModule(nRansacIteration, threshold);

    _matchingPipeline = new MatchingPipeline(baseCornerDetectionModule, basePointsMatchingModule, nullptr, baseInlierModule);

    //edit modules values


    connect(_featurePatchRadius, qOverload<int>(&QSpinBox::valueChanged), this, [basePointsMatchingModule] (int val) {
        basePointsMatchingModule->setPatchRadius(val);
    });

    reconfigureCornerDetectorOptions();
    reconfigureInlierSelectorOptions();

}


void CornerMatchingEditor::reconfigureCornerDetectorOptions() {
    if (_cornerOptionsLayout == nullptr) {
        return;
    }

    //clear the element, if an element is present
    QLayoutItem *item = _cornerOptionsLayout->takeAt(0);

    if (item != nullptr) {
        if (item->widget()) {
            delete item->widget();
        }
        delete item;
    }

    QWidget* configWidget = _matchingPipeline->cornerModule()->getConfigurationWidget(this);

    _cornerOptionsLayout->addWidget(configWidget);
}

void CornerMatchingEditor::reconfigureInlierSelectorOptions() {
    if (_inlierOptionsLayout == nullptr) {
        return;
    }

    //clear the element, if an element is present
    if (_inlierOptionsLayout->count() > 1) { //configurartion widget has been added
        QLayoutItem *item = _inlierOptionsLayout->takeAt(1);

        if (item != nullptr) {
            if (item->widget()) {
                delete item->widget();
            }
            delete item;
        }
    }

    QWidget* configWidget = _matchingPipeline->inlierModule()->getConfigurationWidget(this);

    _inlierOptionsLayout->addWidget(configWidget);

}

void CornerMatchingEditor::compute() {

    _saveButton->setEnabled(false);

    if (_imgData1.empty()) {

        _imageDisplay1->update();
        _imageDisplay2->update();

        return;
    }

    if (_imgData2.empty()) {

        _imageDisplay1->update();
        _imageDisplay2->update();

        return;
    }

    QVector<QPointF> aoi1 = _aoiOverlay1->getPointSet();
    QVector<QPointF> aoi2 = _aoiOverlay2->getPointSet();

    _img1PtDelta = QPointF(0,0);
    MaskedImageExtractionData img1AoiData;

    _img2PtDelta = QPointF(0,0);
    MaskedImageExtractionData img2AoiData;

    if (aoi1.size() >= 3) {
        img1AoiData =
            getMatchingDataWithAoi(_imgData1, _imgHolder1->base_mask, aoi1);
        _img1PtDelta = img1AoiData.pointsDelta;
    }

    if (aoi2.size() >= 3) {
        img2AoiData =
            getMatchingDataWithAoi(_imgData2, _imgHolder2->base_mask, aoi2);
        _img2PtDelta = img2AoiData.pointsDelta;
    }

    if (aoi1.size() >= 3 and aoi2.size() >= 3) {
        _matchingPipeline->setupMaskPipeline(img1AoiData.img, img1AoiData.mask,
                                             img2AoiData.img, img2AoiData.mask);
    } else if (aoi1.size() >= 3) {
        _matchingPipeline->setupMaskPipeline(img1AoiData.img, img1AoiData.mask,
                                             _imgData2, _imgHolder2->base_mask);
    } else if (aoi2.size() >= 3) {
        _matchingPipeline->setupMaskPipeline(_imgData1, _imgHolder1->base_mask,
                                             img2AoiData.img, img2AoiData.mask);
    } else {
        _matchingPipeline->setupMaskPipeline(_imgData1, _imgHolder1->base_mask,
                                             _imgData2, _imgHolder2->base_mask);
    }

    bool verbose = true;
    _matchingPipeline->runAllSteps(verbose);

    std::vector<std::array<float, 2>> const& corners1 = _matchingPipeline->corners1();
    std::vector<std::array<float, 2>> const& corners2 = _matchingPipeline->corners2();

    std::vector<std::array<int,2>> const& assignements = _matchingPipeline->assignements();
    QSet<int> inliers(_matchingPipeline->inliers().begin(), _matchingPipeline->inliers().end());

    std::cout << "Selected inliers:";

    for (int id : inliers) {
        std::cout << " " << id;
    }

    std::cout << std::endl;

    QVector<QPointF> points1;
    QVector<QPointF> points2;

    QVector<QColor> points1Colors;
    QVector<QColor> points2Colors;

    points1.reserve(assignements.size());
    points2.reserve(assignements.size());

    points1Colors.reserve(assignements.size());
    points2Colors.reserve(assignements.size());

    QColor inlierColor(10,150,30);
    QColor outlierColor(255,50,50);

    for (int i = 0; i < assignements.size(); i++) {
        std::array<int,2> const& assignement = assignements[i];

        int f1_idx = assignement[0];
        int f2_idx = assignement[1];

        if (f1_idx >= (int) corners1.size()) {
            continue;
        }

        if (f2_idx >= (int) corners2.size()) {
            continue;
        }

        auto& f1 = corners1[f1_idx];
        auto& f2 = corners2[f2_idx];

        points1.push_back(QPointF(f1[1], f1[0]) + _img1PtDelta);
        points2.push_back(QPointF(f2[1], f2[0]) + _img2PtDelta);

        if (inliers.contains(i)) {
            points1Colors.push_back(inlierColor);
            points2Colors.push_back(inlierColor);
        } else {
            points1Colors.push_back(outlierColor);
            points2Colors.push_back(outlierColor);
        }
    }

    _pointsOverlay1->setPointSet(points1);
    _pointsOverlay2->setPointSet(points2);

    _pointsOverlay1->setColorMap(points1Colors);
    _pointsOverlay2->setColorMap(points2Colors);

    if (_matchBuilder1 != nullptr and _matchBuilder2 != nullptr) {
        _saveButton->setEnabled(true);
    }

}

void CornerMatchingEditor::writeCorrespondanceSet() {

    if (_matchingPipeline == nullptr) {
        return;
    }

    if (_matchBuilder1 == nullptr or _matchBuilder2 == nullptr) {
        return;
    }

    auto[uvs1, uvs2] = _matchingPipeline->filteredCorners();

    for (std::array<float,2> & uv : uvs1) {
        uv[0] += _img1PtDelta.y();
        uv[1] += _img1PtDelta.x();
    }

    for (std::array<float,2> & uv : uvs2) {
        uv[0] += _img2PtDelta.y();
        uv[1] += _img2PtDelta.x();
    }

    Project* project = activeProject();

    if (project == nullptr) {
        QMessageBox::warning(this,
                             QObject::tr("Could not import correspondences"),
                             QObject::tr("Could not get project to create datablock!"));
        return;
    }

    auto status = CorrespondencesSet::writeUVCorrespondancesToSet(_matchBuilder1, uvs1, _matchBuilder2, uvs2, project);

    if (!status.isValid()) {
        QMessageBox::warning(this,
                             QObject::tr("Could not import correspondences"),
                             status.errorMessage());
    }

}

void CornerMatchingEditor::buildImageViewContextMenu(QPoint const& pos,
                                                     ImageWidget* imageDisplay) {

    if (imageDisplay != _imageDisplay1 and
        imageDisplay != _imageDisplay2) {
        return;
    }

    PolygonOverlay* aoiOverlay;
    if (imageDisplay == _imageDisplay1) {
        aoiOverlay = _aoiOverlay1;
    }
    if (imageDisplay == _imageDisplay2) {
        aoiOverlay = _aoiOverlay2;
    }

    QMenu menu;

    QAction* setupAOI = menu.addAction(tr("Setup AOI"));
    QAction* clearAOI = menu.addAction(tr("Clear AOI"));

    connect(setupAOI, &QAction::triggered, this, [this, imageDisplay, aoiOverlay] () {
        setupAoi(imageDisplay, aoiOverlay);
    });

    connect(clearAOI, &QAction::triggered, this, [this, aoiOverlay] () {
        clearAoi(aoiOverlay);
    });

    menu.exec(imageDisplay->mapToGlobal(pos));
}

void CornerMatchingEditor::setupAoi(ImageWidget* imageDisplay, PolygonOverlay* aoiOverlay) {

    if (_aoiDrawingTool != nullptr) { //tool is already active
        return;
    }

    _aoiDrawingTool = new CornerMatchingEditorAreaOfInterestDrawingTool(this);
    connect(_aoiDrawingTool, &QObject::destroyed, this, [this] () {
        _aoiDrawingTool = nullptr;
    });

    _aoiDrawingTool->startDrawing(imageDisplay, aoiOverlay);

}
void CornerMatchingEditor::clearAoi(PolygonOverlay* aoiOverlay) {
    if (aoiOverlay == nullptr) {
        return;
    }
    aoiOverlay->setPointSet({});
}

CornerMatchingEditor::MaskedImageExtractionData CornerMatchingEditor::getMatchingDataWithAoi(
    Multidim::Array<float, 3> const& img,
    Multidim::Array<bool, 2> const& mask,
    QVector<QPointF> const& aoi) {

    MaskedImageExtractionData ret;

    auto in_shape = img.shape();

    QPointF range(0,0);
    QPointF delta(in_shape[1],in_shape[0]);

    for (QPointF const& pt : aoi) {
        range.rx() = std::max(range.x(), pt.x());
        range.ry() = std::max(range.y(), pt.y());

        delta.rx() = std::min(delta.x(), pt.x());
        delta.ry() = std::min(delta.y(), pt.y());
    }

    delta.rx() = std::max<double>(delta.x(), 0);
    delta.ry() = std::max<double>(delta.y(), 0);

    range.rx() = std::min<double>(range.x(), in_shape[1]);
    range.ry() = std::min<double>(range.y(), in_shape[0]);

    std::array<int,2> idxs0;
    idxs0[0] = std::floor(delta.y());
    idxs0[1] = std::floor(delta.x());


    std::array<int,2> idxsl;
    idxsl[0] = std::ceil(range.y());
    idxsl[1] = std::ceil(range.x());

    ret.pointsDelta = QPointF(idxs0[1], idxs0[0]);

    ret.img = Multidim::Array<float,3>(idxsl[0] - idxs0[0], idxsl[1] - idxs0[1], in_shape[2]);
    ret.mask = Multidim::Array<bool,2>(idxsl[0] - idxs0[0], idxsl[1] - idxs0[1]);

    QPolygonF aoiPolygon(aoi);

    #pragma omp parallel for
    for (int i = idxs0[0]; i < idxsl[0]; i++) {
        for (int j = idxs0[1]; j < idxsl[1]; j++) {
            for (int c = 0; c < in_shape[2]; c++) {
                ret.img.atUnchecked(i-idxs0[0], j-idxs0[1],c) =
                    img.valueUnchecked(i,j,c);
            }
            bool maskVal = true;
            if (!mask.empty()) {
                maskVal = mask.valueOrAlt({i, j}, false);
            }
            QPointF pt(j,i);
            maskVal = maskVal and aoiPolygon.containsPoint(pt, Qt::WindingFill);
            ret.mask.atUnchecked(i-idxs0[0], j-idxs0[1]) = maskVal;
        }
    }

    return ret;
}

CornerMatchingTestEditorFactory::CornerMatchingTestEditorFactory(QObject* parent) :
    EditorFactory(parent)
{

}

QString CornerMatchingTestEditorFactory::TypeDescrName() const {
    return tr("Corner matching test editor");
}
QString CornerMatchingTestEditorFactory::itemClassName() const {
    return CornerMatchingEditor::staticMetaObject.className();
}
Editor* CornerMatchingTestEditorFactory::factorizeEditor(QWidget* parent) const {
    return new CornerMatchingEditor(parent);
}

CornerMatchingEditorAreaOfInterestDrawingTool::CornerMatchingEditorAreaOfInterestDrawingTool(CornerMatchingEditor* parent) :
    QObject(parent) {

}


void CornerMatchingEditorAreaOfInterestDrawingTool::startDrawing(ImageWidget* target, PolygonOverlay* overlay) {
    if (target == nullptr or overlay == nullptr) {
        return;
    }

    _previous = overlay->getPointSet();
    overlay->setPointSet({}); //reset the polygon to start a new one.
    overlay->setClosed(false);

    target->installEventFilter(this);

    _mouseTrackingPreviousState = target->hasMouseTracking();
    target->setMouseTracking(true);

    _overlay = overlay;
    _target = target;

}

bool CornerMatchingEditorAreaOfInterestDrawingTool::eventFilter(QObject *watched, QEvent *event) {

    if (event->type() == QEvent::MouseMove) {
        QMouseEvent* e = static_cast<QMouseEvent*>(event);
        mouseMoved(e->pos());
        return true;
    }

    if (event->type() == QEvent::MouseButtonDblClick) {
        QMouseEvent* e = static_cast<QMouseEvent*>(event);
        closeAndExit();
        return true;
    }

    if (event->type() == QEvent::MouseButtonRelease) {
        QMouseEvent* e = static_cast<QMouseEvent*>(event);

        if (e->modifiers() == Qt::NoModifier and e->button() == Qt::LeftButton) {
            addPoint(e->pos());
            return true;
        } else {
            return true;
        }
    }

    if (event->type() == QEvent::KeyPress) {
        QKeyEvent* e = static_cast<QKeyEvent*>(event);

        if (e->modifiers() == Qt::NoModifier and e->key() == Qt::Key_Escape) {
            cancelAndExit();
            return true;
        }

        if (e->modifiers() == Qt::NoModifier and e->key() == Qt::Key_Enter) {
            closeAndExit();
            return true;
        }
    }

    return false;
}

void CornerMatchingEditorAreaOfInterestDrawingTool::cancelAndExit() {

    if (_target != nullptr) {
        _target->removeEventFilter(this);
        _target->setMouseTracking(_mouseTrackingPreviousState);
    }

    if (_overlay == nullptr) {
        return;
    }
    _overlay->setPointSet(_previous);
    _overlay->setClosed(true);

    deleteLater();
}
void CornerMatchingEditorAreaOfInterestDrawingTool::closeAndExit() {

    if (_target != nullptr) {
        _target->removeEventFilter(this);
        _target->setMouseTracking(_mouseTrackingPreviousState);
    }

    if (_overlay == nullptr) {
        return;
    }
    _overlay->removeLastPoint();
    _overlay->setClosed(true);

    deleteLater();

}
void CornerMatchingEditorAreaOfInterestDrawingTool::addPoint(QPoint const& clickPos) {
    if (_target == nullptr or _overlay == nullptr) {
        return;
    }

    _overlay->appendPoint(_target->widgetToImageCoordinates(clickPos));

}
void CornerMatchingEditorAreaOfInterestDrawingTool::mouseMoved(const QPoint &movePos) {
    if (_target == nullptr or _overlay == nullptr) {
        return;
    }

    _overlay->replaceLastPoint(_target->widgetToImageCoordinates(movePos));

}

} // namespace StereoVisionApp
