#include <QtTest/QtTest>

#include <random>

#include "geo/earthGravitationModel.h"

class BenchmarkSphericalHarmonics : public QObject
{
    Q_OBJECT
public:

private Q_SLOTS:

    void initTestCase();

    void legendreFunction_data();
    void legendreFunction();

    void legendreFunctionCached_data();
    void legendreFunctionCached();

    void legendreFunctionOptimizedOrderCached_data();
    void legendreFunctionOptimizedOrderCached();

    void normalizedLegendreFunctionCached_data();
    void normalizedLegendreFunctionCached();

private:

    std::default_random_engine _re;
};

void BenchmarkSphericalHarmonics::initTestCase() {
    std::random_device rd;
    _re.seed(rd());

    constexpr int floatSize = sizeof(float);
    constexpr int doubleSize = sizeof(double);
    constexpr int longDoubleSize = sizeof(long double);

    qInfo() << "Float size: " << floatSize << ", Double size: " << doubleSize << ", long double size: " << longDoubleSize;
}

void BenchmarkSphericalHarmonics::legendreFunction_data() {
    QTest::addColumn<int>("maxOrder");

    QTest::newRow("Reasonable") << 150;
    QTest::newRow("Like EGM96") << 360;
}
void BenchmarkSphericalHarmonics::legendreFunction() {

    QFETCH(int, maxOrder);

    constexpr int longDoubleSize = sizeof(long double);

    if (longDoubleSize <= 4 and maxOrder > 50) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    if (longDoubleSize <= 8 and maxOrder > 100) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    std::uniform_real_distribution<long double> xDist(-1,1);
    long double x = xDist(_re);

    QBENCHMARK {
        for (int l = 0; l <= maxOrder; l++) {
            for (int m = 0; m <= l; m++) {
                long double val = StereoVisionApp::Geo::LegendrePolynomSphericalHarmonicsStable(l,m,x);
                QVERIFY2(std::isfinite(val), qPrintable(QString("Non finite value for l = %1 and m = %2").arg(l).arg(m)));
            }
        }
    }
}

void BenchmarkSphericalHarmonics::legendreFunctionCached_data() {
    QTest::addColumn<int>("maxOrder");

    QTest::newRow("Reasonable") << 150;
    QTest::newRow("Like EGM96") << 360;
}
void BenchmarkSphericalHarmonics::legendreFunctionCached() {

    QFETCH(int, maxOrder);

    constexpr int longDoubleSize = sizeof(long double);

    if (longDoubleSize <= 4 and maxOrder > 50) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    if (longDoubleSize <= 8 and maxOrder > 100) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    std::uniform_real_distribution<long double> xDist(-1,1);
    long double x = xDist(_re);

    StereoVisionApp::Geo::LegendrePolynomSphericalHarmonicsStableCachedEvaluator<long double> evaluator(maxOrder, maxOrder, x);

    QBENCHMARK {
        for (int l = 0; l <= maxOrder; l++) {
            for (int m = 0; m <= l; m++) {
                long double val = evaluator(l,m);
                QVERIFY2(std::isfinite(val), qPrintable(QString("Non finite value for l = %1 and m = %2").arg(l).arg(m)));
            }
        }
    }

}

void BenchmarkSphericalHarmonics::legendreFunctionOptimizedOrderCached_data() {
    QTest::addColumn<int>("maxOrder");

    QTest::newRow("Reasonable") << 150;
    QTest::newRow("Like EGM96") << 360;
}
void BenchmarkSphericalHarmonics::legendreFunctionOptimizedOrderCached() {

    QFETCH(int, maxOrder);

    constexpr int longDoubleSize = sizeof(long double);

    if (longDoubleSize <= 4 and maxOrder > 50) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    if (longDoubleSize <= 8 and maxOrder > 100) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    std::uniform_real_distribution<long double> xDist(-1,1);
    long double x = xDist(_re);

    StereoVisionApp::Geo::LegendrePolynomSphericalHarmonicsStableCachedEvaluator<long double> evaluator(maxOrder, maxOrder, x);

    QBENCHMARK {
        for (int m = 0; m <= maxOrder; m++) {
            for (int l = m; l <= maxOrder; l++) {
                long double val = evaluator(l,m);
                QVERIFY2(std::isfinite(val), qPrintable(QString("Non finite value for l = %1 and m = %2").arg(l).arg(m)));
            }
        }
    }

}

void BenchmarkSphericalHarmonics::normalizedLegendreFunctionCached_data() {
    QTest::addColumn<int>("maxOrder");

    QTest::newRow("Reasonable") << 150;
    QTest::newRow("Like EGM96") << 360;
}
void BenchmarkSphericalHarmonics::normalizedLegendreFunctionCached() {

    QFETCH(int, maxOrder);

    using ComputeT = double;

    constexpr int longDoubleSize = sizeof(long double);

    if (longDoubleSize <= 4 and maxOrder > 50) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    if (longDoubleSize <= 8 and maxOrder > 100) {
        QSKIP(qPrintable(QString("Long double with size %1 has not enough precision for computation at max order %2").arg(longDoubleSize).arg(maxOrder)));
    }

    std::uniform_real_distribution<ComputeT> xDist(-M_PI,M_PI);
    ComputeT x = xDist(_re);

    StereoVisionApp::Geo::LegendreFunctionSphericalHarmonicsStableCachedEvaluator<ComputeT> evaluator(maxOrder, maxOrder, x);

    QBENCHMARK {
        for (int m = 0; m <= maxOrder; m++) {
            for (int l = m; l <= maxOrder; l++) {
                ComputeT val = evaluator(l,m);
                QVERIFY2(std::isfinite(val), qPrintable(QString("Non finite value for l = %1 and m = %2").arg(l).arg(m)));
            }
        }
    }
}

QTEST_MAIN(BenchmarkSphericalHarmonics);
#include "main.moc"
