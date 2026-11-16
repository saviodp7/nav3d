#pragma once

#include <cstdlib>

namespace nav3d_util {

class LineIterator {
  public:
    LineIterator(int x0, int y0, int x1, int y1)
        : m_x0(x0), m_y0(y0), m_x1(x1), m_y1(y1), m_x(x0), m_y(y0), m_deltax(std::abs(x1 - x0)),
          m_deltay(std::abs(y1 - y0)), m_curpixel(0) {
        if (m_x1 >= m_x0) {
            m_xinc1 = 1;
            m_xinc2 = 1;
        } else {
            m_xinc1 = -1;
            m_xinc2 = -1;
        }

        if (m_y1 >= m_y0) {
            m_yinc1 = 1;
            m_yinc2 = 1;
        } else {
            m_yinc1 = -1;
            m_yinc2 = -1;
        }

        if (m_deltax >= m_deltay) {
            m_xinc1 = 0;
            m_yinc2 = 0;
            m_den = m_deltax;
            m_num = m_deltax / 2;
            m_numadd = m_deltay;
            m_numpixels = m_deltax;
        } else {
            m_xinc2 = 0;
            m_yinc1 = 0;
            m_den = m_deltay;
            m_num = m_deltay / 2;
            m_numadd = m_deltax;
            m_numpixels = m_deltay;
        }
    }

    bool isValid() const { return m_curpixel <= m_numpixels; }

    void advance() {
        m_num += m_numadd;
        if (m_num >= m_den) {
            m_num -= m_den;
            m_x += m_xinc1;
            m_y += m_yinc1;
        }
        m_x += m_xinc2;
        m_y += m_yinc2;
        ++m_curpixel;
    }

    int getX() const { return m_x; }
    int getY() const { return m_y; }

    int getX0() const { return m_x0; }
    int getY0() const { return m_y0; }

    int getX1() const { return m_x1; }
    int getY1() const { return m_y1; }

  private:
    int m_x0;
    int m_y0;
    int m_x1;
    int m_y1;

    int m_x;
    int m_y;

    int m_deltax;
    int m_deltay;

    int m_curpixel;

    int m_xinc1{0};
    int m_xinc2{0};
    int m_yinc1{0};
    int m_yinc2{0};
    int m_den{0};
    int m_num{0};
    int m_numadd{0};
    int m_numpixels{0};
};

} // namespace nav3d_util
