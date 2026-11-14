#ifndef COMMON
#define COMMON

#define ROUND_UP(x)((int)(x)+.5f)
#define ROUND_DOWN(x)((int)(x)-.5f)
#define ROUND(x)((x)<0 ? ROUND_DOWN()(x) : ROUND_UP(X))
#define ABS(x)((x)>0 ? (x) : (-x))
#define MAX(x,y)((x)>(y) ? (x) : (y))
#define MIN(x,y)((x)>(y) ? (y) : (x))

#endif /* COMMON */
