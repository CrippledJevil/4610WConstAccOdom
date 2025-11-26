#include "utils.h"

float utils::degToRad(float deg){
    return deg * (M_PI / 180.0f);
}

float utils::radToDeg(float rad){
    return rad * (180.0f / M_PI);
}

float utils::wrapAngle180(float angle){
    while(angle > 180.0f) angle -= 360.0f;
    while(angle <= -180.0f) angle += 360.0f;
    return angle;
}

float utils::wrapAngle360(float angle){
    while(angle >= 360.0f) angle -= 360.0f;
    while(angle < 0.0f) angle += 360.0f;
    return angle;
}

float utils::distanceBetweenPoints(Point2d p1, Point2d p2){
    return sqrtf((p2.x - p1.x)*(p2.x - p1.x) + (p2.y - p1.y)*(p2.y - p1.y));
}

float utils::angleBetweenPoints(Point2d p1, Point2d p2){
    return radToDeg(atan2f(p2.y - p1.y, p2.x - p1.x));
}

float utils::clamp(float val, float min, float max){
    if(val < min) return min;
    if(val > max) return max;
    return val;
}

float utils::toVolt(float percent){
    return percent * 3.0f / 25.0f;
}

float utils::toPercent(float volt){
    return volt * 25.0f / 3.0f;
}

float utils::angleDiff(float angle1, float angle2) {
    float diff = angle1 - angle2;
    return wrapAngle180(diff);  // Returns the smallest angle difference
}

float utils::mmToInches(float mm){
    return mm / 25.4f;
}

float utils::inchesToMm(float inches){
    return inches * 25.4f;
}

float utils::evilahhericlerp(float a, float b, float t){
    return a + (b-a) * t;
}