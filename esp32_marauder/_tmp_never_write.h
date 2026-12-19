#include "configs.h"
#include "BootSplashBitmap.h"
#include "DisplayLine.h"
#include "lang_var.h"
#if defined(HAS_TOUCH) && defined(HAS_ILI9341) && !defined(HAS_CYD_TOUCH) && !defined(HAS_CAP_TOUCH)
  #include <Preferences.h>
#endif
#include "Display.h"