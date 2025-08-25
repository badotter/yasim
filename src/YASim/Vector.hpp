#ifndef _VECTOR_HPP
#define _VECTOR_HPP

#include <cassert>

namespace yasim {

/**
 * Excruciatingly simple vector-of-pointers class.  Easy & useful.
 * No support for addition of elements anywhere but at the end of the
 * list, nor for removal of elements.  Does not delete (or interpret
 * in any way) its contents.
 */
class Vector {
public:
    Vector();
    ~Vector();
    int   add(void* p);
    void* get(int i) const;
    void  set(int i, void* p);
    int   size() const;
    bool  empty() const;
    void  clear();
    void* remove(int i);  // Remove and return object at index i

private:
    void realloc();

    int _nelem {0};
    int _sz {0};
    void** _array {nullptr};
};

inline Vector::Vector()
{
    _nelem = 0;
    _sz = 0;
    _array = nullptr;
}

inline Vector::~Vector()
{
    delete[] _array;
}

inline int Vector::add(void* p)
{
    if(_sz == _nelem)
        realloc();
    _array[_sz] = p;
    return _sz++;
}


inline void* Vector::get(int i) const
{
    if (i < 0 || i >= _sz) {
        printf("VECTOR BOUNDS ERROR: get(%d) but size is %d\n", i, _sz);
        printf("Vector address: %p, _array: %p\n", (void*)this, (void*)_array);
        fflush(stdout);
        // Print a stack trace hint
        printf("This Vector access is out of bounds!\n");
        fflush(stdout);
    }
    assert((i >= 0) && (i < _sz));
    return _array[i];
}

inline void Vector::set(int i, void* p)
{
    if (i < 0 || i >= _sz) {
        printf("VECTOR BOUNDS ERROR: set(%d) but size is %d\n", i, _sz);
        printf("Vector address: %p, _array: %p\n", (void*)this, (void*)_array);
        fflush(stdout);
    }
    assert((i >= 0) && (i < _sz));
    _array[i] = p;
}

inline void* Vector::remove(int i)
{
    if (i < 0 || i >= _sz) {
        printf("VECTOR BOUNDS ERROR: remove(%d) but size is %d\n", i, _sz);
        printf("Vector address: %p, _array: %p\n", (void*)this, (void*)_array);
        fflush(stdout);
    }
    assert((i >= 0) && (i < _sz));
    void* obj = _array[i];
    
    // Move all elements after i down by one
    for(int j = i; j < _sz - 1; j++) {
        _array[j] = _array[j + 1];
    }
    _sz--;
    
    return obj;
}

inline void Vector::realloc()
{
    _nelem = 2*_nelem + 1;
    void** array = new void*[_nelem];
    for(int i=0; i<_sz; i++)
        array[i] = _array[i];
    delete[] _array;
    _array = array;
}

inline int Vector::size() const
{
    return _sz;
}

inline bool Vector::empty() const
{
    return _sz == 0;
}

inline void Vector::clear()
{
    _sz = 0;  // Don't delete the array, just reset size
}

}; // namespace yasim
#endif // _VECTOR_HPP