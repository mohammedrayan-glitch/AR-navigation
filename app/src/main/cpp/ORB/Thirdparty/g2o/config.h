#ifndef G2O_CONFIG_H
#define G2O_CONFIG_H

// g2o was compiled with OpenMP support
#define G2O_OPENMP 1

// No CHOLMOD on Android
/* #undef G2O_HAVE_CHOLMOD */

// No CSparse on Android
/* #undef G2O_HAVE_CSPARSE */

// No OpenGL viewer on Android
/* #undef G2O_HAVE_OPENGL */

// Built as static libs in this project
/* #undef G2O_SHARED_LIBS */

#ifdef EIGEN_DEFAULT_TO_ROW_MAJOR
#error "g2o requires column major Eigen matrices (see http://eigen.tuxfamily.org/dox/TopicPreprocessorDirectives.html)"
#endif

#define G2O_CXX_COMPILER "Clang (Android NDK)"

#endif