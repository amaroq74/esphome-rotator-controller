//cal.cpp - Calibration library.
//Copyright (c) 2015-2018 Julie VK3FOWL and Joe VK3YSP
//For more information please visit http://www.sarcnet.org
//Released under the GNU General Public License.
//Provides calibration objects for each axis
//The offset and scaling factors are accumulated by sampling data
//
// RTH
// Changed data types
// Code cleanup

#include "cal.h"

//Public methods

Cal::Cal() {
   //Constructor
   reset();
}

void Cal::reset() {
   //Reset the maximum and minimum values
   _min = 32768.0f;
   _max = -32769.0f;
}

void Cal::compute() {
   //Compute the offset and scaling factors
   offset = (_max + _min) / 2.0;
   scale = (_max - _min) /  2.0;
}
bool Cal::sample(float a, bool changed) {

   //Process a new calibration sample
   if (a > _max) {
      _max = a;
      compute();
      changed = true;
   }
   if (a < _min) {
      _min = a;
      compute();
      changed = true;
   }
   return changed;
}
