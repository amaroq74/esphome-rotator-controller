//cal.h - Calibration library.
//Copyright (c) 2015-2018 Julie VK3FOWL and Joe VK3YSP
//For more information please visit http://www.sarcnet.org
//Released under the GNU General Public License.
//Provides calibration objects for each axis
//The offset and scaling factors are accumulated by sampling data
//
// RTH
// Changed data types
// Code cleanup

#ifndef CAL_H
#define CAL_H

class Cal {
   public:
      Cal();
      void reset();
      void compute();
      bool sample(float a, bool changed);
      float offset;
      float scale;
   private:
      float _min;
      float _max;
};
#endif
