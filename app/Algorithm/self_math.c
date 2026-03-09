#include "self_math.h"

/*
    DeathZoom
*/
float DeathZoom(float input, float center, float death)
{
	if(abs(input - center) < death) return center;
	return input;
}