#include "displacementanalysis.h"
#include <cstdlib>
#include <iostream>
#include <limits>

struct Sample { int id; int frameIndex; double x; double y; double z; };

void require(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

int main()
{
    DisplacementAnalysisResult result;
    QString error;
    auto run = [&](std::initializer_list<Sample> samples) {
        return analyzeDisplacement(QVector<Sample>(samples), &result, &error);
    };
    require(run({{1,2,6,8,0},{1,0,0,0,0},{1,1,3,4,0}}), "unsorted line");
    require(result.steps.size() == 2 && std::abs(result.meanStep - 5) < 1e-12,
            "3D frame delta magnitude");
    require(result.hasLinearity && std::abs(result.linearity - 1) < 1e-12
            && result.orthogonalRms < 1e-7, "straight line");
    require(run({{1,0,0,0,0},{1,1,1,0,0},{1,2,1,1,0},{1,3,0,1,0}}), "square");
    require(std::abs(result.linearity - 0.5) < 1e-12
            && std::abs(result.orthogonalRms - 0.5) < 1e-12, "curved spatial trajectory");
    require(run({{1,0,0,0,0},{1,1,0,0,0},{1,3,9,0,0},{1,4,10,0,0}}), "gap");
    require(result.steps.size() == 2 && result.skippedGapCount == 1
            && result.meanStep == 0.5, "do not bridge missing frames");
    require(run({{1,0,5,6,7},{1,1,5,6,7}}), "stationary");
    require(!result.hasLinearity && result.meanStep == 0, "stationary undefined linearity");
    require(run({{1,0,0,0,0},{1,1,1,0,0},{2,0,100,100,100},{2,1,101,100,100},
                 {3,0,1000,0,0}}), "multiple markers");
    require(result.markerCount == 2 && result.observationCount == 4
            && result.steps.size() == 2 && result.linearity == 1,
            "center separately and exclude singleton");
    require(run({{1,0,0,0,0},{1,1,1,0,0},{2,0,0,0,0},{2,1,0,1,0}}), "different directions");
    require(std::abs(result.linearity - 0.5) < 1e-12, "shared spatial direction");
    require(!run({{1,0,0,0,0},{1,2,1,0,0}}) && result.steps.isEmpty(), "no adjacent data/reset");
    require(!run({{1,0,0,0,0},{1,0,1,0,0}}), "duplicate frame");
    require(!run({{1,0,0,0,0},{1,1,std::numeric_limits<double>::infinity(),0,0}}), "infinity");
    require(!run({}), "empty input");
    std::cout << "Displacement analysis tests passed\n";
}
