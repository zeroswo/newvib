#ifndef ALGORITHMSETTINGS_H
#define ALGORITHMSETTINGS_H
#include "findcircleparameters.h"
#include "markermatcher.h"
#include "templatematch.h"
struct AlgorithmSettings {
    FindCircleParameters detection;
    MarkerMatchParameters spatial;
    MarkerMatchParameters temporal;
    TemplateMatchParameters templateMatching;
};
#endif
