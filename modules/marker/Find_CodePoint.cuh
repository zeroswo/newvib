#ifndef __FIND_CODEPOINT_H__
#define __FIND_CODEPOINT_H__
#include <iostream>
#include <stdio.h>
#include<vector>
//#include <opencv2/opencv.hpp>



#include <cmath>

#include"Extract_edge.cuh"
#include"CCL.cuh"
#include "utils.cuh"
#include "timer.h"
#include"CannyGPU.h"
#include"Elliptic_Fitt.cuh"
#include"Decode.cuh"
//#include"Decode.cuh"

#define PI acos(-1)

//using namespace cv;
;

bool PointCmp(cv::Point a, cv::Point b, cv::Point center);
void ClockwiseSortPoints(std::vector<cv::Point>& vPoints);
void FindCodePoint(cv::Mat sourceImage, cv::Point2i ROI, std::vector< cv::Point3d >& CodePoint);

#endif
