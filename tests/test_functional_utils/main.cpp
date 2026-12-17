#include <QtTest/QtTest>

#include "utils/functional.h"
#include "sparsesolver/costfunctors/posedecoratorfunctors.h"
#include "sparsesolver/costfunctors/gravityDecorators.h"
#include "sparsesolver/costfunctors/stochasticprocessaggregator.h"
#include "sparsesolver/costfunctors/latticeDecorator.h"

#include <random>
#include <time.h>

#include <StereoVision/geometry/rotations.h>

class TestFunctionalUtils : public QObject
{
    Q_OBJECT
public:

private Q_SLOTS:

    void initTestCase();

    void testTupleCaller();

    void testGenericDecorators();

    void testPoseDecorators();

    void testPoseBuilderHelpers();

    void testGravityDecorators();

    void testStochasticProcessAggregator();

    void testLatticeInterpolatorDecorator();

protected:

    std::default_random_engine _re;

};

void TestFunctionalUtils::initTestCase() {

    srand(time(nullptr));
    std::random_device rd;
    _re.seed(rd());

}

template<int nArgs, int copyArgId, int argSize>
struct DynamicIdentityArgFunctor {
    DynamicIdentityArgFunctor() {

    }

    template <typename T>
    bool operator()(T const* const* parameters, T* residuals) const {

        for (int i = 0; i < argSize; i++) {
            residuals[i] = parameters[copyArgId][i];
        }

        return true;
    }

};

template<int copyArgId>
struct TwoPosesIdentityArgFunctor {
    TwoPosesIdentityArgFunctor() {

    }

    template <typename T>
    bool operator()(T const* r1, T const* t1, T const* r2, T const* t2, T* residuals) const {

        std::array<T const*, 4> args = {r1,t1,r2,t2};

        T const* src = args[copyArgId];

        for (int i = 0; i < 3; i++) {
            residuals[i] = src[i];
        }

        return true;
    }

};

template<int argSize>
struct IdentityArgFunctor {
    IdentityArgFunctor() {

    }

    template <typename T>
    bool operator()(T const* parameter, T* residuals) const {

        for (int i = 0; i < argSize; i++) {
            residuals[i] = parameter[i];
        }

        return true;
    }

};

void TestFunctionalUtils::testTupleCaller() {

    //test tuple manip
    std::tuple<int,double,int> strangeData(42,3.14159265,42);
    std::tuple<int,int> removed = StereoVisionApp::CallFromTuple::removeArgFromTuple<1>(strangeData);

    int charmed = 69;

    std::tuple<int,int&,int> charmedData = StereoVisionApp::CallFromTuple::insertArgInTuple<1,int&>(removed,charmed);

    QCOMPARE(std::get<1>(charmedData),69);

    charmed = 27;
    QCOMPARE(std::get<1>(charmedData),charmed);
    QCOMPARE(std::get<1>(charmedData),27);
    QCOMPARE(&std::get<1>(charmedData),&charmed);

    //test call to function
    std::get<0>(charmedData) = 33;
    std::get<2>(charmedData) = 6;

    auto callable = [] (int const& source, int& target, int retVal) {

        target = source;
        return retVal;
    };

    int val = StereoVisionApp::CallFromTuple::call(callable, charmedData);
    QCOMPARE(std::get<1>(charmedData),std::get<0>(charmedData));
    QCOMPARE(std::get<1>(charmedData),33);
    QCOMPARE(val,std::get<2>(charmedData));
    QCOMPARE(val,6);

}



void TestFunctionalUtils::testGenericDecorators() {

    constexpr int argsSize = 3;
    using FiniteDiffFunctor = StereoVisionApp::FiniteDifference<IdentityArgFunctor<argsSize>,argsSize,0>;

    constexpr int nWeights = 3;
    using WeightSumFunctor = StereoVisionApp::WeightedParamsSum<StereoVisionApp::AddParam<StereoVisionApp::AddParam<IdentityArgFunctor<argsSize>,1>,2>,argsSize,0,1,2>;

    constexpr int nRedos = 10;

    std::uniform_real_distribution<double> random_dist_base(-1,1);

    //finite difference
    for (int i = 0; i < nRedos; i++) {

        double dt = 1e-3;

        std::array<double, argsSize> arg1;
        std::array<double, argsSize> arg2;
        std::array<double, argsSize> expected;

        for (int i = 0; i < argsSize; i++) {
            arg1[i] = random_dist_base(_re);
            arg2[i] = random_dist_base(_re);
            expected[i] = (arg2[i] - arg1[i])/dt;
        }

        std::array<double, argsSize> res;

        FiniteDiffFunctor func(dt);

        func(arg1.data(), arg2.data(), res.data());

        for (int i = 0; i < argsSize; i++) {
            QCOMPARE(res[i], expected[i]);
        }
    }

    //weighted sum
    for (int i = 0; i < nRedos; i++) {

        double dt = 1e-3;

        std::array<double, nWeights> weights;
        std::array<double, argsSize> arg1;
        std::array<double, argsSize> arg2;
        std::array<double, argsSize> arg3;
        std::array<double, argsSize> expected;

        for (int i = 0; i < nWeights; i++) {
            weights[i] = random_dist_base(_re);
        }
        for (int i = 0; i < argsSize; i++) {
            arg1[i] = random_dist_base(_re);
            arg2[i] = random_dist_base(_re);
            arg3[i] = random_dist_base(_re);
            expected[i] = weights[0]*arg1[i] + weights[1]*arg2[i] + weights[2]*arg3[i];
        }

        std::array<double, argsSize> res;

        WeightSumFunctor func(weights);

        func(arg1.data(), arg2.data(), arg3.data(), res.data());

        for (int i = 0; i < argsSize; i++) {
            QCOMPARE(res[i], expected[i]);
        }
    }

}

void TestFunctionalUtils::testPoseDecorators() {

    class IdentityPose {
    public:
        IdentityPose() {

        }

        bool operator()(const double* r,
                        const double* t,
                        double* res) const {
            for (int i = 0; i < 3; i++) {
                res[i] = r[i];
                res[i+3] = t[i];
            }

            return true;
        }
    };

    constexpr int nRedos = 10;

    for (int i = 0; i < nRedos; i++) {

        StereoVision::Geometry::RigidBodyTransform<double> pose(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose2(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());

        StereoVision::Geometry::RigidBodyTransform<double> outPose;

        std::array<double,3> r_in;
        std::array<double,3> t_in;

        std::array<double,3> r_in2;
        std::array<double,3> t_in2;

        for (int i = 0; i < 3; i++) {
            r_in[i] = pose.r[i];
            t_in[i] = pose.t[i];

            r_in2[i] = pose2.r[i];
            t_in2[i] = pose2.t[i];
        }

        std::array<double,6> out;

        auto reconfigureOutPose = [&out, &outPose] () {

            for (int i = 0; i < 3; i++) {
                outPose.r[i] = out[i];
                outPose.t[i] = out[i+3];
            }
        };

        auto verifyPoseIsZero = [] (StereoVision::Geometry::RigidBodyTransform<double> const& pose) {

            for (int i = 0; i < 3; i++) {
                QVERIFY(std::abs(pose.r[i]) < 1e-4);
                QVERIFY(std::abs(pose.t[i]) < 1e-4);
            }
        };

        IdentityPose indentity_functor;

        //Test invert pose decorator
        using Invert = StereoVisionApp::InvertPose<IdentityPose, 0>;

        Invert invert_functor;

        constexpr bool typeCheckInvert =
                std::is_same_v<decltype (invert_functor(r_in.data(), t_in.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckInvert, "Type of invert decorated function is not consistent with initial function");

        bool ok = invert_functor(r_in.data(), t_in.data(), out.data());

        QVERIFY2(ok, "Decorated invert function unexpectly returned false");

        reconfigureOutPose();

        StereoVision::Geometry::RigidBodyTransform<double> inverseDelta =
                pose*outPose;

        verifyPoseIsZero(inverseDelta);

        //test interpolate pose
        std::random_device rd;
        std::default_random_engine re;
        re.seed(rd());

        double w = std::uniform_real_distribution<double>(0,1)(re);

        StereoVision::Geometry::RigidBodyTransform<double> interpolated =
                StereoVision::Geometry::interpolateRigidBodyTransformOnManifold(w, pose,
                                                                                1 - w, pose2);

        using Interpolate = StereoVisionApp::InterpolatedPose<IdentityPose,0>;

        Interpolate interpolate_functor(w, 1-w);

        constexpr bool typeCheckInterpolate =
                std::is_same_v<decltype (interpolate_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckInterpolate, "Type of interpolate decorated function is not consistent with initial function");

        ok = interpolate_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data());

        QVERIFY2(ok, "Decorated interpolated function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta =
                interpolated.inverse()*outPose;

        verifyPoseIsZero(inverseDelta);


        //test transform pose
        using TransformBefore = StereoVisionApp::PoseTransform<IdentityPose, StereoVisionApp::PoseTransformDirection::SourceToInitial, 0>;
        using TransformAfter = StereoVisionApp::PoseTransform<IdentityPose, StereoVisionApp::PoseTransformDirection::FinalToTarget, 0>;

        TransformBefore transform_before_functor(pose2);
        TransformAfter transform_after_functor(pose2);

        constexpr bool typeCheckTransform =
                std::is_same_v<decltype (transform_before_functor(r_in.data(), t_in.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))> and
                std::is_same_v<decltype (transform_after_functor(r_in.data(), t_in.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckTransform, "Type of transform decorated functions is not consistent with initial function");

        ok = transform_before_functor(r_in.data(), t_in.data(), out.data());

        QVERIFY2(ok, "Decorated transform before function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = pose2.inverse()*pose.inverse()*outPose;
        verifyPoseIsZero(inverseDelta);

        ok = transform_after_functor(r_in.data(), t_in.data(), out.data());

        QVERIFY2(ok, "Decorated transform after function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = pose.inverse()*pose2.inverse()*outPose;
        verifyPoseIsZero(inverseDelta);

        //test lever arm pose

        constexpr int B2WS2B = StereoVisionApp::Sensor2Body | StereoVisionApp::Body2World;
        constexpr int W2BS2B = StereoVisionApp::Sensor2Body | StereoVisionApp::World2Body;
        constexpr int B2WB2S = StereoVisionApp::Body2Sensor | StereoVisionApp::Body2World;
        constexpr int W2BB2S = StereoVisionApp::Body2Sensor | StereoVisionApp::World2Body;

        using LeverArmB2WS2B = StereoVisionApp::LeverArm<IdentityPose,B2WS2B,0>;
        using LeverArmW2BS2B = StereoVisionApp::LeverArm<IdentityPose,W2BS2B,0>;
        using LeverArmB2WB2S = StereoVisionApp::LeverArm<IdentityPose,B2WB2S,0>;
        using LeverArmW2BB2S = StereoVisionApp::LeverArm<IdentityPose,W2BB2S,0>;

        LeverArmB2WS2B leverarm_B2WS2B_functor;
        LeverArmW2BS2B leverarm_W2BS2B_functor;
        LeverArmB2WB2S leverarm_B2WB2S_functor;
        LeverArmW2BB2S leverarm_W2BB2S_functor;

        constexpr bool typeCheckLeverArm =
                std::is_same_v<decltype (leverarm_B2WS2B_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))> and
                std::is_same_v<decltype (leverarm_W2BS2B_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))> and
                std::is_same_v<decltype (leverarm_B2WB2S_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))> and
                std::is_same_v<decltype (leverarm_W2BB2S_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckLeverArm, "Type of lever arm decorated functions is not consistent with initial function");

        ok = leverarm_B2WS2B_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data());

        QVERIFY2(ok, "Decorated lever arm B2WS2B function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = (pose*pose2) * outPose.inverse();
        verifyPoseIsZero(inverseDelta);


        ok = leverarm_W2BS2B_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data());

        QVERIFY2(ok, "Decorated lever arm W2BS2B function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = (pose2.inverse()*pose) * outPose.inverse();
        verifyPoseIsZero(inverseDelta);


        ok = leverarm_B2WB2S_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data());

        QVERIFY2(ok, "Decorated lever arm B2WB2S function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = (pose*pose2.inverse()) * outPose.inverse();
        verifyPoseIsZero(inverseDelta);


        ok = leverarm_W2BB2S_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data());

        QVERIFY2(ok, "Decorated lever arm W2BB2S function unexpectly returned false");

        reconfigureOutPose();

        inverseDelta = (pose2*pose) * outPose.inverse();
        verifyPoseIsZero(inverseDelta);

        using WithMoreOrientation = StereoVisionApp::AddOrientation<IdentityPose,1>;

        WithMoreOrientation with_orientation_functor;

        constexpr bool typeCheckWithMoreOrientation =
            std::is_same_v<decltype (with_orientation_functor(r_in.data(), r_in2.data(), t_in.data(), out.data())),
                           decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckWithMoreOrientation, "Type of with more orientation decorated function is not consistent with initial function");

        ok = with_orientation_functor(r_in.data(), r_in2.data(), t_in.data(), out.data());

        QVERIFY2(ok, "Decorated with more orientation function unexpectly returned false");

        reconfigureOutPose();

        StereoVision::Geometry::RigidBodyTransform<double> withMoreOrientationDelta =
            pose*outPose.inverse();

        verifyPoseIsZero(withMoreOrientationDelta);


        using WithMorePose = StereoVisionApp::AddPose<IdentityPose,0>;

        WithMorePose with_more_pose_functor;

        constexpr bool typeCheckWithMorePose =
            std::is_same_v<decltype (with_more_pose_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                           decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckWithMorePose,
                      "Type of with lever arm and more orientation decorated function is not consistent with initial function");

        ok = with_more_pose_functor(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(),out.data());

        QVERIFY2(ok, "Decorated with more orientation function unexpectly returned false");

        reconfigureOutPose();

        StereoVision::Geometry::RigidBodyTransform<double> withMorePoseDelta =
            pose2*outPose.inverse();

        verifyPoseIsZero(withMorePoseDelta);

        constexpr int poseConfig = StereoVisionApp::Sensor2Body | StereoVisionApp::Body2World;
        using WithMounting = StereoVisionApp::ApplyLeverArm<WithMorePose, 0, 2, poseConfig>;

        WithMounting with_mounting;

        constexpr bool typeCheckWithMounting =
            std::is_same_v<decltype (with_mounting(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(), out.data())),
                           decltype (indentity_functor(r_in.data(), t_in.data(), out.data()))>;

        static_assert (typeCheckWithMounting,
                      "Type of with lever arm and more orientation decorated function is not consistent with initial function");

        ok = with_mounting(r_in.data(), t_in.data(), r_in2.data(), t_in2.data(),out.data());

        QVERIFY2(ok, "Decorated with more orientation function unexpectly returned false");

        reconfigureOutPose();

        StereoVision::Geometry::RigidBodyTransform<double> p2p = pose2*pose;
        StereoVision::Geometry::RigidBodyTransform<double> pp2 = pose*pose2;

        StereoVision::Geometry::RigidBodyTransform<double> withMountingDelta =
            (pose2*pose)*outPose.inverse();

        verifyPoseIsZero(withMountingDelta);


    }

}



void TestFunctionalUtils::testPoseBuilderHelpers() {

    using SinglePoseRotCopyFunc = DynamicIdentityArgFunctor<2, 0, 3>;
    using SinglePosePosCopyFunc = DynamicIdentityArgFunctor<2, 1, 3>;

    constexpr int nRuns = 5;

    for (int i = 0; i < nRuns; i++) {

        StereoVision::Geometry::RigidBodyTransform<double> identity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        StereoVision::Geometry::RigidBodyTransform<double> pose(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose2(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose3(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());

        StereoVision::Geometry::RigidBodyTransform<double> outPose;
        StereoVision::Geometry::RigidBodyTransform<double> expectedOutPose;

        std::array<double,3> r_in;
        std::array<double,3> t_in;

        std::array<double,3> r_in2;
        std::array<double,3> t_in2;

        for (int i = 0; i < 3; i++) {
            r_in[i] = pose.r[i];
            t_in[i] = pose.t[i];

            r_in2[i] = pose2.r[i];
            t_in2[i] = pose2.t[i];
        }

        std::array<double,3> r_out;
        std::array<double,3> t_out;

        std::vector<double*> parameters = {r_in.data(), t_in.data(), r_in2.data(), t_in2.data()};
        std::vector<int> baseParametersSizeInfos = {3,3};
        std::vector<int> joinParametersSizeInfos = {3,3,3,3};

        constexpr StereoVisionApp::PoseTransformDirection poseTransformDirection =
            StereoVisionApp::PoseTransformDirection::SourceToInitial;

        constexpr int LeverArmConfiguration = StereoVisionApp::Body2World|StereoVisionApp::Sensor2Body;

        constexpr int poseParamIdx = 0;
        constexpr int nResiduals = 3;

        constexpr int stride = 4;

        using SingleRotBuildHelper = StereoVisionApp::ModifiedPoseCostFunctionBuilderHelper
            <SinglePoseRotCopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdx, nResiduals>;

        using SinglePosBuildHelper = StereoVisionApp::ModifiedPoseCostFunctionBuilderHelper
            <SinglePosePosCopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdx, nResiduals>;

        //with nothing

        auto singleRotFunctionData = SingleRotBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
            parameters.data(),
            baseParametersSizeInfos,
            identity,
            nullptr,
            nullptr);

        auto singlePosFunctionData = SinglePosBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
                parameters.data(),
                baseParametersSizeInfos,
                identity,
                nullptr,
                nullptr);

        QVERIFY(singleRotFunctionData.costFunction != nullptr);
        QVERIFY(singlePosFunctionData.costFunction != nullptr);

        QCOMPARE(singleRotFunctionData.params.size(), baseParametersSizeInfos.size());

        QCOMPARE(singlePosFunctionData.params.size(), baseParametersSizeInfos.size());

        QCOMPARE(singleRotFunctionData.costFunction->parameter_block_sizes().size(), singleRotFunctionData.params.size());
        QCOMPARE(singlePosFunctionData.costFunction->parameter_block_sizes().size(), singlePosFunctionData.params.size());

        bool rotOk = singleRotFunctionData.costFunction->Evaluate(singleRotFunctionData.params.data(), r_out.data(), nullptr);
        bool posOk = singlePosFunctionData.costFunction->Evaluate(singlePosFunctionData.params.data(), t_out.data(), nullptr);

        QVERIFY(rotOk);
        QVERIFY(posOk);

        for (int i = 0; i < 3; i++) {
            QCOMPARE(r_out[i], r_in[i]);
            QCOMPARE(t_out[i], t_in[i]);
        }

        delete singleRotFunctionData.costFunction;
        delete singlePosFunctionData.costFunction;

        //with a rigid transform

        singleRotFunctionData = SingleRotBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
                parameters.data(),
                baseParametersSizeInfos,
                pose2,
                nullptr,
                nullptr);

        singlePosFunctionData = SinglePosBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
                parameters.data(),
                baseParametersSizeInfos,
                pose2,
                nullptr,
                nullptr);

        QVERIFY(singleRotFunctionData.costFunction != nullptr);
        QVERIFY(singlePosFunctionData.costFunction != nullptr);

        QCOMPARE(singleRotFunctionData.params.size(), baseParametersSizeInfos.size());
        QCOMPARE(singlePosFunctionData.params.size(), baseParametersSizeInfos.size());

        QCOMPARE(singleRotFunctionData.costFunction->parameter_block_sizes().size(), singleRotFunctionData.params.size());
        QCOMPARE(singlePosFunctionData.costFunction->parameter_block_sizes().size(), singlePosFunctionData.params.size());

        rotOk = singleRotFunctionData.costFunction->Evaluate(singleRotFunctionData.params.data(), r_out.data(), nullptr);
        posOk = singlePosFunctionData.costFunction->Evaluate(singlePosFunctionData.params.data(), t_out.data(), nullptr);

        QVERIFY(rotOk);
        QVERIFY(posOk);

        expectedOutPose = pose*pose2;

        for (int i = 0; i < 3; i++) {
            QCOMPARE(r_out[i], expectedOutPose.r[i]);
            QCOMPARE(t_out[i], expectedOutPose.t[i]);
        }

        delete singleRotFunctionData.costFunction;
        delete singlePosFunctionData.costFunction;

        //with lever arm

        singleRotFunctionData = SingleRotBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
                parameters.data(),
                baseParametersSizeInfos,
                identity,
                r_in2.data(),
                t_in2.data());

        singlePosFunctionData = SinglePosBuildHelper::buildPoseShiftedDynamicCostFunction<stride>
            (
                parameters.data(),
                baseParametersSizeInfos,
                identity,
                r_in2.data(),
                t_in2.data());

        QVERIFY(singleRotFunctionData.costFunction != nullptr);
        QVERIFY(singlePosFunctionData.costFunction != nullptr);

        QCOMPARE(singleRotFunctionData.params.size(), joinParametersSizeInfos.size());
        QCOMPARE(singlePosFunctionData.params.size(), joinParametersSizeInfos.size());

        QCOMPARE(singleRotFunctionData.costFunction->parameter_block_sizes().size(), singleRotFunctionData.params.size());
        QCOMPARE(singlePosFunctionData.costFunction->parameter_block_sizes().size(), singlePosFunctionData.params.size());

        rotOk = singleRotFunctionData.costFunction->Evaluate(singleRotFunctionData.params.data(), r_out.data(), nullptr);
        posOk = singlePosFunctionData.costFunction->Evaluate(singlePosFunctionData.params.data(), t_out.data(), nullptr);

        QVERIFY(rotOk);
        QVERIFY(posOk);

        expectedOutPose = pose*pose2;

        for (int i = 0; i < 3; i++) {
            QCOMPARE(r_out[i], expectedOutPose.r[i]);
            QCOMPARE(t_out[i], expectedOutPose.t[i]);
        }

    }

    using MultiPoseRot1CopyFunc = DynamicIdentityArgFunctor<4, 0, 3>;
    using MultiPosePos1CopyFunc = DynamicIdentityArgFunctor<4, 1, 3>;

    using MultiPoseRot2CopyFunc = DynamicIdentityArgFunctor<4, 2, 3>;
    using MultiPosePos2CopyFunc = DynamicIdentityArgFunctor<4, 3, 3>;

    using MultiPoseRot1CopyStaticFunc = TwoPosesIdentityArgFunctor<0>;
    using MultiPosePos1CopyStaticFunc = TwoPosesIdentityArgFunctor<1>;

    using MultiPoseRot2CopyStaticFunc = TwoPosesIdentityArgFunctor<2>;
    using MultiPosePos2CopyStaticFunc = TwoPosesIdentityArgFunctor<3>;

    for (int i = 0; i < nRuns; i++) {

        StereoVision::Geometry::RigidBodyTransform<double> identity(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        StereoVision::Geometry::RigidBodyTransform<double> pose1(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose2(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose3(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());
        StereoVision::Geometry::RigidBodyTransform<double> pose4(Eigen::Vector3d::Random(), Eigen::Vector3d::Random());

        StereoVision::Geometry::RigidBodyTransform<double> outPose;
        StereoVision::Geometry::RigidBodyTransform<double> expectedOutPose;

        std::array<double,3> r_in1;
        std::array<double,3> t_in1;

        std::array<double,3> r_in2;
        std::array<double,3> t_in2;

        std::array<double,3> r_in3;
        std::array<double,3> t_in3;

        std::array<double,3> r_in4;
        std::array<double,3> t_in4;

        for (int i = 0; i < 3; i++) {
            r_in1[i] = pose1.r[i];
            t_in1[i] = pose1.t[i];

            r_in2[i] = pose2.r[i];
            t_in2[i] = pose2.t[i];

            r_in3[i] = pose3.r[i];
            t_in3[i] = pose3.t[i];

            r_in4[i] = pose4.r[i];
            t_in4[i] = pose4.t[i];
        }

        std::array<double,3> r_out1;
        std::array<double,3> t_out1;

        std::array<double,3> r_out2;
        std::array<double,3> t_out2;

        std::vector<double*> parameters = {r_in1.data(), t_in1.data(), r_in2.data(), t_in2.data()};
        std::vector<int> baseParametersSizeInfos = {3,3,3,3};
        std::vector<int> joinParametersSizeInfos = {3,3,3,3,3,3,3,3};

        constexpr StereoVisionApp::PoseTransformDirection poseTransformDirection =
            StereoVisionApp::PoseTransformDirection::SourceToInitial;

        constexpr int LeverArmConfiguration = StereoVisionApp::Body2World|StereoVisionApp::Sensor2Body;

        using poseParamIdxs = std::index_sequence<0,2>;
        constexpr int nResiduals = 3;

        constexpr int stride = 4;

        using MultiRot1BuildHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPoseRot1CopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals>;

        using MultiPos1BuildHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPosePos1CopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals>;

        using MultiRot2BuildHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPoseRot2CopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals>;

        using MultiPos2BuildHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPosePos2CopyFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals>;

        using MultiRot1BuildStaticHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPoseRot1CopyStaticFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals,
                                                                                                       3, 3, 3, 3>;

        using MultiPos1BuildStaticHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPosePos1CopyStaticFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals,
                                                                                                       3, 3, 3, 3>;

        using MultiRot2BuildStaticHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPoseRot2CopyStaticFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals,
                                                                                                       3, 3, 3, 3>;

        using MultiPos2BuildStaticHelper = StereoVisionApp::ModifiedMultiPoseCostFunctionBuilderHelper
            <MultiPosePos2CopyStaticFunc, poseTransformDirection, LeverArmConfiguration, poseParamIdxs, nResiduals,
                                                                                                       3, 3, 3, 3>;

        struct PoseInfosData {
            const StereoVision::Geometry::RigidBodyTransform<double> offset; //fixed offset applied on top of the parametrized pose.
            double *leverArmOrientation; //parameter for the lever arm orientation
            double *leverArmPosition; //parameter for the lever arm orientation
        };

        auto evaluateDynamicMulti = [&] (PoseInfosData const& pose1Infos,
                                 PoseInfosData const& pose2Infos,
                                 StereoVision::Geometry::RigidBodyTransform<double> const& expectedOut1,
                                 StereoVision::Geometry::RigidBodyTransform<double> const& expectedOut2) {

            auto multiRot1FunctionData = MultiRot1BuildHelper::buildPoseShiftedDynamicCostFunction<stride>
                (
                    parameters.data(),
                    baseParametersSizeInfos,
                    MultiRot1BuildHelper::PoseDataContainer{
                                                            MultiRot1BuildHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiRot1BuildHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}}
                    );

            auto multiPos1FunctionData = MultiPos1BuildHelper::buildPoseShiftedDynamicCostFunction<stride>
                (
                    parameters.data(),
                    baseParametersSizeInfos,
                    MultiPos1BuildHelper::PoseDataContainer{
                                                            MultiPos1BuildHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiPos1BuildHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}});

            auto multiRot2FunctionData = MultiRot2BuildHelper::buildPoseShiftedDynamicCostFunction<stride>
                (
                    parameters.data(),
                    baseParametersSizeInfos,
                    MultiRot2BuildHelper::PoseDataContainer{
                                                            MultiRot2BuildHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiRot2BuildHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}}
                    );

            auto multiPos2FunctionData = MultiPos2BuildHelper::buildPoseShiftedDynamicCostFunction<stride>
                (
                    parameters.data(),
                    baseParametersSizeInfos,
                    MultiPos2BuildHelper::PoseDataContainer{
                                                            MultiPos2BuildHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiPos2BuildHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}});

            QVERIFY(multiRot1FunctionData.costFunction != nullptr);
            QVERIFY(multiPos1FunctionData.costFunction != nullptr);
            QVERIFY(multiRot2FunctionData.costFunction != nullptr);
            QVERIFY(multiPos2FunctionData.costFunction != nullptr);

            int expectedSize = baseParametersSizeInfos.size();

            if (pose1Infos.leverArmOrientation != nullptr and pose1Infos.leverArmPosition != nullptr) {
                expectedSize += 2;
            }

            if (pose2Infos.leverArmOrientation != nullptr and pose2Infos.leverArmPosition != nullptr) {
                expectedSize += 2;
            }

            QCOMPARE(multiRot1FunctionData.params.size(), expectedSize);
            QCOMPARE(multiPos1FunctionData.params.size(), expectedSize);
            QCOMPARE(multiRot2FunctionData.params.size(), expectedSize);
            QCOMPARE(multiPos2FunctionData.params.size(), expectedSize);

            QCOMPARE(multiRot1FunctionData.costFunction->parameter_block_sizes().size(), multiRot1FunctionData.params.size());
            QCOMPARE(multiPos1FunctionData.costFunction->parameter_block_sizes().size(), multiPos1FunctionData.params.size());
            QCOMPARE(multiRot2FunctionData.costFunction->parameter_block_sizes().size(), multiRot1FunctionData.params.size());
            QCOMPARE(multiPos2FunctionData.costFunction->parameter_block_sizes().size(), multiPos1FunctionData.params.size());

            bool rot1Ok = multiRot1FunctionData.costFunction->Evaluate(multiRot1FunctionData.params.data(), r_out1.data(), nullptr);
            bool pos1Ok = multiPos1FunctionData.costFunction->Evaluate(multiPos1FunctionData.params.data(), t_out1.data(), nullptr);
            bool rot2Ok = multiRot2FunctionData.costFunction->Evaluate(multiRot2FunctionData.params.data(), r_out2.data(), nullptr);
            bool pos2Ok = multiPos2FunctionData.costFunction->Evaluate(multiPos2FunctionData.params.data(), t_out2.data(), nullptr);

            QVERIFY(rot1Ok);
            QVERIFY(pos1Ok);
            QVERIFY(rot2Ok);
            QVERIFY(pos2Ok);

            for (int i = 0; i < 3; i++) {
                QCOMPARE(r_out1[i], expectedOut1.r[i]);
                QCOMPARE(t_out1[i], expectedOut1.t[i]);
                QCOMPARE(r_out2[i], expectedOut2.r[i]);
                QCOMPARE(t_out2[i], expectedOut2.t[i]);
            }

            delete multiRot1FunctionData.costFunction;
            delete multiPos1FunctionData.costFunction;
            delete multiRot2FunctionData.costFunction;
            delete multiPos2FunctionData.costFunction;

        };

        auto evaluateStaticMulti = [&] (PoseInfosData const& pose1Infos,
                                        PoseInfosData const& pose2Infos,
                                        StereoVision::Geometry::RigidBodyTransform<double> const& expectedOut1,
                                        StereoVision::Geometry::RigidBodyTransform<double> const& expectedOut2) {

            auto multiRot1FunctionData = MultiRot1BuildStaticHelper::buildPoseShiftedCostFunction
                (
                    parameters.data(),
                    MultiRot1BuildStaticHelper::PoseDataContainer{
                                                            MultiRot1BuildStaticHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiRot1BuildStaticHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}}
                    );

            auto multiPos1FunctionData = MultiPos1BuildStaticHelper::buildPoseShiftedCostFunction
                (
                    parameters.data(),
                    MultiPos1BuildStaticHelper::PoseDataContainer{
                                                            MultiPos1BuildStaticHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiPos1BuildStaticHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}});

            auto multiRot2FunctionData = MultiRot2BuildStaticHelper::buildPoseShiftedCostFunction
                (
                    parameters.data(),
                    MultiRot2BuildStaticHelper::PoseDataContainer{
                                                            MultiRot2BuildStaticHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiRot2BuildStaticHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}}
                    );

            auto multiPos2FunctionData = MultiPos2BuildStaticHelper::buildPoseShiftedCostFunction
                (
                    parameters.data(),
                    MultiPos2BuildStaticHelper::PoseDataContainer{
                                                            MultiPos2BuildStaticHelper::PoseModificationData{pose1Infos.offset, pose1Infos.leverArmOrientation, pose1Infos.leverArmPosition},
                                                            MultiPos2BuildStaticHelper::PoseModificationData{pose2Infos.offset, pose2Infos.leverArmOrientation, pose2Infos.leverArmPosition}});

            QVERIFY(multiRot1FunctionData.costFunction != nullptr);
            QVERIFY(multiPos1FunctionData.costFunction != nullptr);
            QVERIFY(multiRot2FunctionData.costFunction != nullptr);
            QVERIFY(multiPos2FunctionData.costFunction != nullptr);

            int expectedSize = baseParametersSizeInfos.size();

            if (pose1Infos.leverArmOrientation != nullptr and pose1Infos.leverArmPosition != nullptr) {
                expectedSize += 2;
            }

            if (pose2Infos.leverArmOrientation != nullptr and pose2Infos.leverArmPosition != nullptr) {
                expectedSize += 2;
            }

            QCOMPARE(multiRot1FunctionData.params.size(), expectedSize);
            QCOMPARE(multiPos1FunctionData.params.size(), expectedSize);
            QCOMPARE(multiRot2FunctionData.params.size(), expectedSize);
            QCOMPARE(multiPos2FunctionData.params.size(), expectedSize);

            QCOMPARE(multiRot1FunctionData.costFunction->parameter_block_sizes().size(), multiRot1FunctionData.params.size());
            QCOMPARE(multiPos1FunctionData.costFunction->parameter_block_sizes().size(), multiPos1FunctionData.params.size());
            QCOMPARE(multiRot2FunctionData.costFunction->parameter_block_sizes().size(), multiRot1FunctionData.params.size());
            QCOMPARE(multiPos2FunctionData.costFunction->parameter_block_sizes().size(), multiPos1FunctionData.params.size());

            bool rot1Ok = multiRot1FunctionData.costFunction->Evaluate(multiRot1FunctionData.params.data(), r_out1.data(), nullptr);
            bool pos1Ok = multiPos1FunctionData.costFunction->Evaluate(multiPos1FunctionData.params.data(), t_out1.data(), nullptr);
            bool rot2Ok = multiRot2FunctionData.costFunction->Evaluate(multiRot2FunctionData.params.data(), r_out2.data(), nullptr);
            bool pos2Ok = multiPos2FunctionData.costFunction->Evaluate(multiPos2FunctionData.params.data(), t_out2.data(), nullptr);

            QVERIFY(rot1Ok);
            QVERIFY(pos1Ok);
            QVERIFY(rot2Ok);
            QVERIFY(pos2Ok);

            for (int i = 0; i < 3; i++) {
                QCOMPARE(r_out1[i], expectedOut1.r[i]);
                QCOMPARE(t_out1[i], expectedOut1.t[i]);
                QCOMPARE(r_out2[i], expectedOut2.r[i]);
                QCOMPARE(t_out2[i], expectedOut2.t[i]);
            }

            delete multiRot1FunctionData.costFunction;
            delete multiPos1FunctionData.costFunction;
            delete multiRot2FunctionData.costFunction;
            delete multiPos2FunctionData.costFunction;

        };

        //with nothing
        evaluateDynamicMulti({identity, nullptr, nullptr}, {identity, nullptr, nullptr}, pose1, pose2);
        evaluateStaticMulti({identity, nullptr, nullptr}, {identity, nullptr, nullptr}, pose1, pose2);

        //with fixed transform
        evaluateDynamicMulti({pose3, nullptr, nullptr}, {pose4, nullptr, nullptr}, pose1*pose3, pose2*pose4);
        evaluateStaticMulti({pose3, nullptr, nullptr}, {pose4, nullptr, nullptr}, pose1*pose3, pose2*pose4);

        //with lever arm transform
        evaluateDynamicMulti({identity, r_in3.data(), t_in3.data()}, {identity, r_in4.data(), t_in4.data()}, pose1*pose3, pose2*pose4);
        evaluateStaticMulti({identity, r_in3.data(), t_in3.data()}, {identity, r_in4.data(), t_in4.data()}, pose1*pose3, pose2*pose4);

        //with combined transform
        evaluateDynamicMulti({pose4, r_in3.data(), t_in3.data()}, {pose3, r_in4.data(), t_in4.data()}, pose1*pose4*pose3, pose2*pose3*pose4);
        evaluateStaticMulti({pose4, r_in3.data(), t_in3.data()}, {pose3, r_in4.data(), t_in4.data()}, pose1*pose4*pose3, pose2*pose3*pose4);
        //with current configuration, we assume the pose is body2world. Initial is node2world, final should be sensor2world,
        // i.e node2world*platform2node*sensor2platform, where node is the node in the factor graph, platform2node is the fixed transform and sensor2platform is the lever arm.

    }

}



void TestFunctionalUtils::testGravityDecorators() {



    class IdentityGravity {
    public:
        IdentityGravity() {

        }

        bool operator()(const double* g,
                        const double* pos,
                        double* res) const {
            (void) pos;
            for (int i = 0; i < 3; i++) {
                res[i] = g[i];
            }

            return true;
        }
    };

    using GravityVecFunctor = StereoVisionApp::GravityReoriented<IdentityGravity,1,0>;

    Eigen::Vector3d earthCenter(0,0,-10);

    GravityVecFunctor functor(earthCenter);

    std::array<double,3> refGrav{0,0,-9.81};
    std::array<double,3> posRef{0,0,0};
    std::array<double,3> posShifted{0,10,-10};

    std::array<double,3> out;

    bool ok = functor(refGrav.data(), posRef.data(), out.data());

    QVERIFY(ok);

    for (int i = 0; i < 3; i++) {
        QCOMPARE(out[i],refGrav[i]);
    }


    ok = functor(refGrav.data(), posShifted.data(), out.data());

    QVERIFY(ok);

    QCOMPARE(out[0],refGrav[0]);
    QCOMPARE(out[1],refGrav[2]);
    QCOMPARE(out[2],refGrav[1]);
}



void TestFunctionalUtils::testStochasticProcessAggregator() {

    std::array<double, 3> expected = {42+27, 33+7, 69+67};
    std::array<double, 3> values = {27, 7, 67};
    std::array<double, 3> d1 = {42, 33, 69};
    std::array<double, 3> d2 = {42, 33, 69};
    std::array<double, 3> d3 = {42, 33, 69};

    double w1 = 0.5;
    double w2 = 0.35;
    double w3 = 0.15;

    std::vector<double const*> params{values.data(), d1.data(), d2.data(), d3.data()};

    constexpr bool isDynamic = true;

    using BaseDynamicFunctorT = DynamicIdentityArgFunctor<1,0,3>;
    using DynamicFunctorT = StereoVisionApp::StochasticProcessAggregator<BaseDynamicFunctorT, isDynamic, 3>;

    constexpr int accumulationArgIdx = 0;

    DynamicFunctorT dFunctor;
    dFunctor.setAccumulationWeights(accumulationArgIdx, {w1, w2, w3});
    dFunctor.setNParams(params.size());

    std::array<double, 3> res;

    bool ok = dFunctor(params.data(), res.data());

    QVERIFY2(ok, "StochasticProcessAggregator with dynamic function unexpectly returned false");

    QCOMPARE(res[0],expected[0]);
    QCOMPARE(res[1],expected[1]);
    QCOMPARE(res[2],expected[2]);

    using BaseFunctorT = IdentityArgFunctor<3>;
    using FunctorT = StereoVisionApp::StochasticProcessAggregator<BaseFunctorT, !isDynamic, 3, 1>;

    FunctorT functor;
    functor.setAccumulationWeights(accumulationArgIdx, {w1, w2, w3});
    functor.setNParams(params.size());

    ok = functor(params.data(), res.data());

    QVERIFY2(ok, "StochasticProcessAggregator with fixed size function unexpectly returned false");

    QCOMPARE(res[0],expected[0]);
    QCOMPARE(res[1],expected[1]);
    QCOMPARE(res[2],expected[2]);

}



template<int argSize, int posSize>
struct IdentityWithPosArgFunctor {
    IdentityWithPosArgFunctor() {

    }

    template <typename T>
    bool operator()(T const* parameter, T const* pos, T* residuals) const {

        for (int i = 0; i < argSize; i++) {
            residuals[i] = parameter[i];
        }

        return true;
    }

};

void TestFunctionalUtils::testLatticeInterpolatorDecorator() {

    Multidim::Array<double, 2> test2DdenseScalarTensor(2,2);
    test2DdenseScalarTensor.atUnchecked(0,0) = 0;
    test2DdenseScalarTensor.atUnchecked(0,1) = 1;
    test2DdenseScalarTensor.atUnchecked(1,0) = 2;
    test2DdenseScalarTensor.atUnchecked(1,1) = 4;

    std::array<double,1> scalarParam = {0};
    std::array<double,3> vecParam = {0,0,0};

    std::array<double,1> scalarResult = {0};
    std::array<double,3> vecResult = {0,0,0};

    constexpr int modifiedParamPos = 0;
    constexpr int posParamPos = 1;

    using CostScalar2D = StereoVisionApp::LatticeInterpolatedParameterDelta<
        IdentityWithPosArgFunctor<1,2>,
        Multidim::Array<double, 2>,
        modifiedParamPos, posParamPos, 1>;

    static_assert(CostScalar2D::Dimensions == 2, "Invalid lattice dimension for cost");
    static_assert(CostScalar2D::posDimensions == 2, "Invalid position dimension for cost");
    static_assert(CostScalar2D::nBatchDims == 0, "Invalid number of batch dimensions in lattice");

    CostScalar2D costScalar2D(test2DdenseScalarTensor,
                              Eigen::Matrix2d::Identity(),
                              Eigen::Vector2d::Zero(),
                              {0,0});


    std::array<double,3> pos2d = {0.5,0.5};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 1.75);

    pos2d = {0.25,0.75};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 1.4375);

    pos2d = {0.,0.};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 0.);

    pos2d = {0.,1.};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 1.);

    pos2d = {1.,0.};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 2.);

    pos2d = {1.,1.};
    costScalar2D(scalarParam.data(), pos2d.data(), scalarResult.data());
    QCOMPARE(scalarResult[0], 4.);

    using CostVec2D = StereoVisionApp::LatticeInterpolatedParameterDelta<
        IdentityWithPosArgFunctor<3,2>,
        Multidim::Array<double, 3>,
        modifiedParamPos, posParamPos, 3>;

    static_assert(CostVec2D::Dimensions == 3, "Invalid lattice dimension for cost");
    static_assert(CostVec2D::posDimensions == 2, "Invalid position dimension for cost");
    static_assert(CostVec2D::nBatchDims == 1, "Invalid number of batch dimensions in lattice");
    static_assert(CostVec2D::LatticeParamBatchDim == 2, "Invalid batch param dim");

    Multidim::Array<double, 3> test2DdenseVecTensor(2,2,3);
    test2DdenseVecTensor.atUnchecked(0,0,0) = 0;
    test2DdenseVecTensor.atUnchecked(0,1,0) = 0;
    test2DdenseVecTensor.atUnchecked(1,0,0) = 1;
    test2DdenseVecTensor.atUnchecked(1,1,0) = 1;

    test2DdenseVecTensor.atUnchecked(0,0,1) = 0;
    test2DdenseVecTensor.atUnchecked(0,1,1) = 1;
    test2DdenseVecTensor.atUnchecked(1,0,1) = 0;
    test2DdenseVecTensor.atUnchecked(1,1,1) = 1;

    test2DdenseVecTensor.atUnchecked(0,0,2) = 0;
    test2DdenseVecTensor.atUnchecked(0,1,2) = 0;
    test2DdenseVecTensor.atUnchecked(1,0,2) = 0;
    test2DdenseVecTensor.atUnchecked(1,1,2) = 0;

    CostVec2D costVec2D(test2DdenseVecTensor,
                        Eigen::Matrix2d::Identity(),
                        Eigen::Vector2d::Zero(),
                        {0,0});

    pos2d = {0.5,0.5};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.5);
    QCOMPARE(vecResult[1], 0.5);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.25,0.75};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.25);
    QCOMPARE(vecResult[1], 0.75);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.25,0.25};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.25);
    QCOMPARE(vecResult[1], 0.25);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.75,0.25};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.75);
    QCOMPARE(vecResult[1], 0.25);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.75,0.75};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.75);
    QCOMPARE(vecResult[1], 0.75);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.,0.};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.);
    QCOMPARE(vecResult[1], 0.);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {1.,0.};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 1.);
    QCOMPARE(vecResult[1], 0.);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {0.,1.};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 0.);
    QCOMPARE(vecResult[1], 1.);
    QCOMPARE(vecResult[2], 0.);

    pos2d = {1.,1.};
    costVec2D(vecParam.data(), pos2d.data(), vecResult.data());
    QCOMPARE(vecResult[0], 1.);
    QCOMPARE(vecResult[1], 1.);
    QCOMPARE(vecResult[2], 0.);
}

QTEST_MAIN(TestFunctionalUtils);
#include "main.moc"
