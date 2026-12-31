#pragma once
#include <stdio.h>
#define LOGERROR(...) fprintf(stderr, __VA_ARGS__)
#define LOGWARNING(...) fprintf(stderr, __VA_ARGS__)
#define LOGINFO(...) fprintf(stderr, __VA_ARGS__)
