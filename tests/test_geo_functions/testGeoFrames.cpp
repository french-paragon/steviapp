#include <QtTest/QtTest>

#include <QMap>

#include "geo/wgs84.h"
#include "geo/egm96.h"
#include "geo/localframes.h"
#include "geo/earthGravitationModel.h"

#include <proj.h>

#include <ceres/jet.h>

using namespace StereoVisionApp;

const char* wgs84_latlon = "EPSG:4326";
const char* wgs84_ecef = "EPSG:4978";

class testGeoFrames : public QObject {
    Q_OBJECT
public:

private Q_SLOTS:

    void initTestCase();

    void testWGS84();
    void testWGS84gravity_data();
    void testWGS84gravity();
    void testEGM96_data();
    void testEGM96();
    void testLocalFrameOnSphere();
    void testSphericalHarmonics();
    void testSphericalHarmonicsValues_data();
    void testSphericalHarmonicsValues();

    void cleanupTestCase();

protected:
    PJ_CONTEXT* _ctx;
    std::default_random_engine _re;
};

void testGeoFrames::initTestCase() {
    _ctx = proj_context_create();
    if (_ctx == nullptr) {
        QSKIP("Failed to init proj context");
    }
    std::random_device rd;
    _re.seed(42);
}

void testGeoFrames::testWGS84() {

    PJ* reprojector = proj_create_crs_to_crs(_ctx, wgs84_latlon, wgs84_ecef, nullptr);

    if (reprojector == nullptr) {
        QSKIP("Failed to init proj crs 2 crs transform");
    }

    std::vector<std::array<double,3>> latLonHeightCoords =
        {{45.576,12.98218,120.21},{89.12,0,2343.27},{0,-179.21,-219.2},{-21.89,119.21,3219.2}};


    std::vector<std::array<double,3>> ecefCoords(latLonHeightCoords.size());

    for (size_t i = 0; i < latLonHeightCoords.size(); i++) {
        PJ_COORD llh;
        llh.lpz.lam = latLonHeightCoords[i][0];
        llh.lpz.phi = latLonHeightCoords[i][1];
        llh.lpz.z = latLonHeightCoords[i][2];

        PJ_COORD ecef = proj_trans(reprojector,PJ_FWD,llh);
        ecefCoords[i][0] = ecef.xyz.x;
        ecefCoords[i][1] = ecef.xyz.y;
        ecefCoords[i][2] = ecef.xyz.z;
    }

    //test forward
    for (size_t i = 0; i < latLonHeightCoords.size(); i++) {
        std::array<double,3> ecefComputed = StereoVisionApp::Geo::WGS84Ellipsoid::LatLonHeight2ECEF(latLonHeightCoords[i]);

        QCOMPARE(ecefComputed[0],ecefCoords[i][0]);
        QCOMPARE(ecefComputed[1],ecefCoords[i][1]);
        QCOMPARE(ecefComputed[2],ecefCoords[i][2]);
    }

    //test backward
    for (size_t i = 0; i < ecefCoords.size(); i++) {
        std::array<double,3> latlonHeightComputed = StereoVisionApp::Geo::WGS84Ellipsoid::Ecef2LatLonHeight(ecefCoords[i]);

        QVERIFY(std::abs(latlonHeightComputed[0] - latLonHeightCoords[i][0]) < 1e-6);
        QVERIFY(std::abs(latlonHeightComputed[1] - latLonHeightCoords[i][1]) < 1e-6);
        QVERIFY(std::abs(latlonHeightComputed[2] - latLonHeightCoords[i][2]) < 1e-6);
    }

    proj_destroy(reprojector);
}
void testGeoFrames::testWGS84gravity_data() {

    QTest::addColumn<double>("latWgs84");
    QTest::addColumn<double>("lonWgs84");
    QTest::addColumn<double>("altWgs84");

    QTest::addColumn<double>("gx");
    QTest::addColumn<double>("gy");
    QTest::addColumn<double>("gz");

    //gt were obtained with the boule python library
    QTest::newRow("Greenwich equator") << 0. << 0. << 0. << 9.78032534e+00 << 0. << 0.;
    QTest::newRow("Point Switzerland") << 45.9832 << 6.38287 << 200. << 6.77197497 << 0.75754864 << 7.0521868;
    QTest::newRow("Point Canadian Arctic") << 80.2873 << -120.38283 << 1000. << -0.83857374 << -1.4302962 << 9.6867516;
    QTest::newRow("Point Indonesia") << -10.3287 << 110.98732 << 500. << -3.44621152 << 8.98362993 << -1.75358459;
}
void testGeoFrames::testWGS84gravity() {

    QFETCH(double, latWgs84);
    QFETCH(double, lonWgs84);
    QFETCH(double, altWgs84);

    QFETCH(double, gx);
    QFETCH(double, gy);
    QFETCH(double, gz);

    std::array<double, 3> wgs84{latWgs84, lonWgs84, altWgs84};

    std::array<double,3> gravityComputed = StereoVisionApp::Geo::WGS84Ellipsoid::gravityGeodetic(wgs84);
    std::array<double,3> gravityExpected = {gx, gy, gz};

    double norm = std::sqrt(gravityComputed[0]*gravityComputed[0] + gravityComputed[1]*gravityComputed[1] + gravityComputed[2]*gravityComputed[2]);
    double norm_e = std::sqrt(gx*gx + gy*gy + gz*gz);

    qInfo() << "Computed g: [" << gravityComputed[0] << ", " << gravityComputed[1] << ", " << gravityComputed[2] << "] norm = " << norm;
    qInfo() << "Expected g: [" << gx << ", " << gy << ", " << gz << "] norm = " << norm_e;

    for (int i = 0; i < 3; i++) {
        QVERIFY(std::abs(gravityComputed[i] - gravityExpected[i]) < 1e-6);
    }

    using ComputeT = double;

    constexpr StereoVisionApp::Geo::TopocentricConvention topoConvention =
        StereoVisionApp::Geo::TopocentricConvention::ENU;
    Eigen::Matrix<ComputeT,3,3> Rlocal2ecef = StereoVisionApp::Geo::localFrame2ECEFFromGeo(wgs84,
                                                                                             topoConvention);
    Eigen::Matrix<ComputeT,3,3> Recef2Local = Rlocal2ecef.transpose();

    StereoVisionApp::Geo::GeopotentialSphericalHarmonicModel<ComputeT> model(
        StereoVisionApp::Geo::WGS84Ellipsoid::harmonicsRadius,
        StereoVisionApp::Geo::WGS84Ellipsoid::harmonicsGM,
        StereoVisionApp::Geo::WGS84Ellipsoid::sphericalHarmonicsCoefficients<ComputeT>());

    std::array<double, 3> pos = StereoVisionApp::Geo::WGS84Ellipsoid::LatLonHeight2ECEF(wgs84);

    std::array<double, 3> g_array = model.evaluateGravityVector(pos);
    Eigen::Matrix<ComputeT,3,1> gHarmonics(g_array[0], g_array[1], g_array[2]);

    qInfo() << "Harmonics g: [" << gHarmonics[0] << ", " << gHarmonics[1] << ", " << gHarmonics[2] << "] norm = " << gHarmonics.norm();
}

void testGeoFrames::testEGM96_data() {

    QTest::addColumn<double>("latWgs84");
    QTest::addColumn<double>("lonWgs84");
    QTest::addColumn<double>("altWgs84");

    QTest::addColumn<double>("expected_potential");
    QTest::addColumn<double>("expected_vertical_deflection_ew");
    QTest::addColumn<double>("expected_vertical_deflection_ns");

    QTest::newRow("Greenwich equator") << 0. << 0. << 0. << 6.252886517017E+07 << 3.826111818858E-01 << -1.635392305219E-01;
    QTest::newRow("Other side equator") << 0. << 180. << 0. << 6.252890421710E+07 << 1.599226916932E+00 << 1.604150706787E+00;
    QTest::newRow("On the equator") << 0. << 143. << 0. << 6.252940275675E+07 << 1.175923757427E+00 << 2.102730975207E+00;
    //QTest::newRow("Near North Pole") << 85. << 0. << 0.;
    QTest::newRow("Point Switzerland") << 45.9832 << 6.38287 << 200. << 6.258297559499E+07 << -5.115431709349E+00 << 1.712592025327E+00;
    QTest::newRow("Point Canadian Arctic") << 80.2873 << -120.38283 << 1000. << 6.262392291716E+07 << -6.932850688506E+00 << -2.563821249611E+00;
    QTest::newRow("Point Indonesia") << -10.3287 << 110.98732 << 500. << 6.252724656466E+07 << -8.321854817124E+00 << -4.254109517173E-01;

}

void testGeoFrames::testEGM96() {

    using ComputeT = double;

    QFETCH(double, latWgs84);
    QFETCH(double, lonWgs84);
    QFETCH(double, altWgs84);

    QFETCH(double, expected_potential);
    QFETCH(double, expected_vertical_deflection_ew);
    QFETCH(double, expected_vertical_deflection_ns);

    std::array<double, 3> wgs84{latWgs84, lonWgs84, altWgs84};

    constexpr StereoVisionApp::Geo::TopocentricConvention topoConvention =
        StereoVisionApp::Geo::TopocentricConvention::ENU;
    Eigen::Matrix<ComputeT,3,3> Rlocal2ecef = StereoVisionApp::Geo::localFrame2ECEFFromGeo(wgs84,
                                                                                      topoConvention);
    Eigen::Matrix<ComputeT,3,3> Recef2Local = Rlocal2ecef.transpose();

    StereoVisionApp::Geo::GeopotentialSphericalHarmonicModel<ComputeT> model(
        StereoVisionApp::Geo::EGM96::radius,
        StereoVisionApp::Geo::EGM96::earth_gravity_constant,
        StereoVisionApp::Geo::EGM96::coefficients<ComputeT>());

    std::array<double, 3> pos = StereoVisionApp::Geo::WGS84Ellipsoid::LatLonHeight2ECEF(wgs84);

    double potential = model.evaluateGravityPotential(pos);

    QCOMPARE(potential, expected_potential);

    std::array<double, 3> g_array = model.evaluateGravityVector(pos);
    Eigen::Matrix<ComputeT,3,1> g(g_array[0], g_array[1], g_array[2]);

    double normG = g.norm();

    Eigen::Matrix<ComputeT,3,1> g_local = Recef2Local*g;

    qInfo() << "g_egm96 = [" << g[0] << ", " << g[1] << ", " << g[2] << "] norm = " << normG;
    qInfo() << "g_egm96_local = [" << g_local[0] << ", " << g_local[1] << ", " << g_local[2] << "] norm = " << normG;

    std::array<double, 3> g_wgs84_array = StereoVisionApp::Geo::WGS84Ellipsoid::gravityEcefModel(pos);
    Eigen::Matrix<ComputeT,3,1> g_wgs84(g_wgs84_array[0], g_wgs84_array[1], g_wgs84_array[2]);

    double normGwgs84 = g_wgs84.norm();

    Eigen::Matrix<ComputeT,3,1> g_wgs84_local = Recef2Local*g_wgs84;

    qInfo() << "g_wgs84 = [" << g_wgs84[0] << ", " << g_wgs84[1] << ", " << g_wgs84[2] << "] norm = " << normGwgs84;
    qInfo() << "g_wgs84_local = [" << g_wgs84_local[0] << ", " << g_wgs84_local[1] << ", " << g_wgs84_local[2] << "] norm = " << normGwgs84;

    double dot = g.dot(g_wgs84);

    std::array<double, 3> dg = {g[0]-g_wgs84[0],  g[1]-g_wgs84[1], g[2]-g_wgs84[2]};
    std::array<double, 3> dg_local = {g_local[0]-g_wgs84_local[0],
                                      g_local[1]-g_wgs84_local[1],
                                      g_local[2]-g_wgs84_local[2]};

    double normDg = std::sqrt(dg[0]*dg[0] +  dg[1]*dg[1] + dg[2]*dg[2]);

    qInfo() << "dg = [" << dg[0] << ", " << dg[1] << ", " << dg[2] << "] "
            << "dg_local = [" << dg_local[0] << ", " << dg_local[1] << ", " << dg_local[2] << "]  norm = " << normDg;

    Eigen::Matrix<ComputeT,3,1> gEw = g_local;
    Eigen::Matrix<ComputeT,3,1> g_wgs84Ew = g_wgs84_local;

    Eigen::Matrix<ComputeT,3,1> gNs = g_local;
    Eigen::Matrix<ComputeT,3,1> g_wgs84Ns = g_wgs84_local;
    gEw[1] = 0;
    g_wgs84Ew[1] = 0;

    gNs[0] = 0;
    g_wgs84Ns[0] = 0;

    double vertical_deflection_abs = std::acos(g_local.dot(g_wgs84_local)/(normG*normGwgs84));
    double vertical_deflection_ew = std::acos(gEw.dot(g_wgs84Ew)/(gEw.norm()*g_wgs84Ew.norm()));
    double vertical_deflection_ns = std::acos(gNs.dot(g_wgs84Ns)/(gNs.norm()*g_wgs84Ns.norm()));

    //local frame is ENU
    if (dg_local[0] < 0) {
        vertical_deflection_ew *= -1;
    }
    if (dg_local[1] < 0) {
        vertical_deflection_ns *= -1;
    }

    //convert to arcsecond of angle
    vertical_deflection_abs *= 180./M_PI * 3600;
    vertical_deflection_ew *= 180./M_PI * 3600;
    vertical_deflection_ns *= 180./M_PI * 3600;

    qInfo() << "d_abs = " << vertical_deflection_abs << ", d_ew = " << vertical_deflection_ew << ", d_ns = " << vertical_deflection_ns;

    for (int i = 0; i < 3; i++) {
        QVERIFY(std::isfinite(g[i]));
    }

    QVERIFY(std::abs(vertical_deflection_ew-expected_vertical_deflection_ew) < 1e-1);
    QVERIFY(std::abs(vertical_deflection_ns-expected_vertical_deflection_ns) < 1e-1);

    QVERIFY(dot > 0);

    QVERIFY(normDg < 2e-1);

}

void testGeoFrames::testLocalFrameOnSphere() {

    std::vector<std::array<double,3>> latLonHeightCoords =
        {{45.576,12.98218,120.21},{89.12,0,2343.27},{0,-179.21,-219.2},{-21.89,119.21,3219.2}};

    //test forward
    for (size_t i = 0; i < latLonHeightCoords.size(); i++) {
        std::array<double,3> ecefComputed = StereoVisionApp::Geo::WGS84Ellipsoid::LatLonHeight2ECEF(latLonHeightCoords[i]);

        Eigen::Vector3d ecef(ecefComputed[0], ecefComputed[1], ecefComputed[2]);

        StereoVision::Geometry::AffineTransform<double> ecef2local = Geo::getLocalCartesianFrameOnSphere(ecef, ecef.norm());

        QVERIFY(ecef2local.isFinite());

        Eigen::Matrix3d check = ecef2local.R.transpose()*ecef2local.R;

        check -= Eigen::Matrix3d::Identity();

        //check R is a rotation matrix
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                QVERIFY(std::abs(check(i,j)) < 1e-8);
            }
        }

        QVERIFY(std::abs(ecef2local.t.norm() - ecef.norm()) < 1e-4);

        Eigen::Vector3d posCheck = -ecef2local.R.transpose()*ecef2local.t;
        //check the origin is the reference point
        for (int i = 0; i < 3; i++) {
            QVERIFY(std::abs(posCheck[i]-ecef[i]) < 1e-4);
        }
    }

}

void testGeoFrames::testSphericalHarmonics() {

    constexpr int maxOrder = 360;

    constexpr int longDoubleSize = sizeof(long double);

    if (longDoubleSize <= 4 and maxOrder > 50) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    if (longDoubleSize <= 8 and maxOrder > 100) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    std::uniform_real_distribution<long double> thetaDist(-M_PI,M_PI);
    long double theta = thetaDist(_re);
    long double x = std::cos(theta);

    StereoVisionApp::Geo::LegendrePolynomSphericalHarmonicsStableCachedEvaluator<long double> evaluator(maxOrder, maxOrder, x);

    StereoVisionApp::Geo::LegendreFunctionSphericalHarmonicsStableCachedEvaluator<long double> evaluatorNormalized(maxOrder, maxOrder, theta);

    ceres::Jet<double, 1> thetaJet(theta);
    thetaJet.v[0] = 1;
    StereoVisionApp::Geo::LegendreFunctionSphericalHarmonicsStableCachedEvaluator<ceres::Jet<double, 1>> evaluatorNormalizedWithDiff(maxOrder, maxOrder, thetaJet);

    for (int l = 0; l <= maxOrder; l++) {
        for (int m = 0; m <= l; m++) {
            long double val_baseline = StereoVisionApp::Geo::LegendrePolynomSphericalHarmonicsStable(l,m,x);
            QVERIFY2(std::isfinite(val_baseline), qPrintable(QString("Non finite value for l = %1 and m = %2 for baseline").arg(l).arg(m)));
            long double val_cached = evaluator(l,m);
            QVERIFY2(std::isfinite(val_cached), qPrintable(QString("Non finite value for l = %1 and m = %2 for cached evaluator").arg(l).arg(m)));
            long double relativeError = std::abs(val_cached - val_baseline)/std::max(std::abs(val_baseline), std::abs(val_cached));
            if (!(relativeError < 1e-4)) {
                qWarning() << "mismatch between cached and baseline solution: baseline = " << std::to_string(val_baseline).c_str()
                           << " cached = " << std::to_string(val_cached).c_str() << " relativeError = "
                           << std::to_string(relativeError).c_str() << " (at order l = " << l << " m = " << m << ")";
            }

            QVERIFY(relativeError < 1e-4);

            long double val_normalized = evaluatorNormalized(l,m);
            QVERIFY2(std::isfinite(val_normalized), qPrintable(QString("Non finite normalized value for l = %1 and m = %2 for normalized evaluator").arg(l).arg(m)));

            long double normFact = double(2*l+1);

            if (m > 0) { // Kaula's 4pi geodesy convention
                normFact *= 2;
            }

            for (int c = 1; c <= l-m; c++) {
                normFact *= c;
            }
            for (int c = 1; c <= l+m; c++) {
                normFact /= c;
            }

            normFact = std::sqrt(normFact);
            if (m%2 != 0) {
                normFact *= -1; //add this because the baseline alternate signs, unlike in Kaula's convention
            }

            relativeError = std::abs(val_normalized - normFact*val_baseline)/std::abs(val_normalized);
            if (!(relativeError < 1e-4)) {
                qWarning() << "mismatch between normalized and baseline solution: theta = " << std::to_string(theta).c_str() << "  x = " << std::to_string(x).c_str()
                           << " baseline = " << std::to_string(val_baseline).c_str()
                           << " normalized = " << std::to_string(val_normalized).c_str()
                           << " normalization factor = " << std::to_string(normFact).c_str() << " relativeError = "
                           << std::to_string(relativeError).c_str() << " (at order l = " << l << " m = " << m << ")";
            }
            QVERIFY(relativeError < 1e-4);

            ceres::Jet<double, 1> val_normalized_with_diff = evaluatorNormalizedWithDiff(l,m);

            QVERIFY(std::abs(val_normalized_with_diff.a - static_cast<double>(val_normalized)) < 1e-10);
            QVERIFY2(std::isfinite(val_normalized_with_diff.v[0]), qPrintable(QString("Non finite normalized derivative for l = %1 and m = %2 for normalized evaluator with jet").arg(l).arg(m)));

        }
    }
}


void testGeoFrames::testSphericalHarmonicsValues_data() {

    QTest::addColumn<int>("m");
    QTest::addColumn<int>("l");
    QTest::addColumn<double>("theta");
    QTest::addColumn<double>("scipy_ref");

    QTest::newRow("zero zero") << 0 << 0 << 0. << 0.7071067811865475;
    QTest::newRow("zero other") << 0 << 0 << 0.87432648 << 0.7071067811865475;

    QTest::newRow("l1 zero") << 0 << 1 << 0. << 1.224744871391589;
    QTest::newRow("l2 zero") << 0 << 2 << 0. << 1.5811388300841898;
    QTest::newRow("l36 zero") << 0 << 36 << 0. << 6.041522986797286;
    QTest::newRow("l1 other") << 0 << 1 << 0.87432648 << 0.78569057559007;
    QTest::newRow("l2 other") << 0 << 2 << 0.87432648 << 0.18548289109566907;
    QTest::newRow("l36 other") << 0 << 36 << 0.87432648 << 0.8725438667997836;

    QTest::newRow("m1 zero") << 1 << 1 << 0. << 0.;
    QTest::newRow("m2 zero") << 2 << 2 << 0. << 0.;
    QTest::newRow("m36 zero") << 36 << 36 << 0. << 0.;
    QTest::newRow("m1 other") << 1 << 1 << 0.87432648 << -0.6643381365799137;
    QTest::newRow("m2 other") << 2 << 2 << 0.87432648 << 0.569774151167801;
    QTest::newRow("m36 other") << 36 << 36 << 0.87432648 << 0.00013241502363576377;

}
void testGeoFrames::testSphericalHarmonicsValues() {

    QFETCH(int, m);
    QFETCH(int, l);
    QFETCH(double, theta);
    QFETCH(double, scipy_ref);

    if (m > l) {
        QSKIP("Invalid degree l and order m provided");
    }

    int maxOrder = l;

    StereoVisionApp::Geo::LegendreFunctionSphericalHarmonicsStableCachedEvaluator<double>
        evaluatorNormalized(maxOrder, maxOrder, theta);

    double val_normalized = evaluatorNormalized(l,m);

    int delta = (m == 0) ? 1 : 0;
    double normFact = std::sqrt(2*(2-delta));
    if (m%2 != 0) {
        normFact *= -1; //add this because the baseline alternate signs, unlike in Kaula's convention
    }

    double correctedRef = normFact*scipy_ref;

    QCOMPARE(val_normalized, correctedRef);
}

void testGeoFrames::cleanupTestCase() {
    if (_ctx != nullptr) {
        proj_context_destroy(_ctx);
    }
}

QTEST_MAIN(testGeoFrames)
#include "testGeoFrames.moc"
