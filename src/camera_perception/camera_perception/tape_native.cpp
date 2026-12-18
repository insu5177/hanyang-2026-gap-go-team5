// Candidate-only evaluation of the original sparse tape filters.
#include <Python.h>
#include <cstdint>
#include <vector>
struct Group { float weight; std::vector<Py_ssize_t> offsets; };
using Filter = std::vector<Group>;
static PyObject *ridges(PyObject *, PyObject *args) {
  PyObject *padded, *weak, *pairs;
  if (!PyArg_ParseTuple(args,"OOO",&padded,&weak,&pairs)) return nullptr;
  Py_buffer p{},w{};
  if (PyObject_GetBuffer(padded,&p,PyBUF_STRIDES)<0) return nullptr;
  if (PyObject_GetBuffer(weak,&w,PyBUF_STRIDES)<0) { PyBuffer_Release(&p); return nullptr; }
  auto release=[&]() { PyBuffer_Release(&p); PyBuffer_Release(&w); };
  if (p.ndim!=2 || w.ndim!=2 || p.itemsize!=2 || w.itemsize!=1 ||
      !PyBuffer_IsContiguous(&p,'C') || !PyBuffer_IsContiguous(&w,'C') ||
      p.shape[0]!=w.shape[0]+40 || p.shape[1]!=w.shape[1]+40) {
    release(); PyErr_SetString(PyExc_ValueError,"Expected padded int16 and uint8 contiguous arrays"); return nullptr;
  }
  std::vector<std::vector<Filter>> filters;
  // Convert the small immutable Python specification before releasing the GIL.
  auto tuple=[](PyObject *o) { if (PyTuple_Check(o)) return true; PyErr_SetString(PyExc_TypeError,"Expected tuple"); return false; };
  if (!tuple(pairs)) { release(); return nullptr; }
  for (Py_ssize_t i=0;i<PyTuple_Size(pairs);++i) {
    auto *pair=PyTuple_GetItem(pairs,i);
    if (!tuple(pair)) { release(); return nullptr; }
    std::vector<Filter> sides;
    for (Py_ssize_t j=0;j<PyTuple_Size(pair);++j) {
      auto *groups=PyTuple_GetItem(pair,j);
      if (!tuple(groups)) { release(); return nullptr; }
      Filter f;
      for (Py_ssize_t k=0;k<PyTuple_Size(groups);++k) {
        double weight; PyObject *points;
        if (!PyArg_ParseTuple(PyTuple_GetItem(groups,k),"dO",&weight,&points) || !tuple(points)) { release(); return nullptr; }
        Group g{static_cast<float>(weight),{}};
        if (PyTuple_Size(points)>1681) { release(); PyErr_SetString(PyExc_ValueError,"Too many samples"); return nullptr; }
        for (Py_ssize_t n=0;n<PyTuple_Size(points);++n) {
          auto *point=PyTuple_GetItem(points,n);
          if (!tuple(point) || PyTuple_Size(point)!=2) { release(); if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError,"Expected offset pair"); return nullptr; }
          auto y=PyLong_AsSsize_t(PyTuple_GetItem(point,0));
          auto x=PyLong_AsSsize_t(PyTuple_GetItem(point,1));
          if (PyErr_Occurred()) { release(); return nullptr; }
          if (x<0 || x>40 || y<0 || y>40) { release(); PyErr_SetString(PyExc_ValueError,"Invalid offset"); return nullptr; }
          g.offsets.push_back(y*p.shape[1]+x);
        }
        f.push_back(std::move(g));
      }
      sides.push_back(std::move(f));
    }
    filters.push_back(std::move(sides));
  }
  auto *output=PyByteArray_FromStringAndSize(nullptr,w.len);
  if (!output) { release(); return nullptr; }
  auto *dst=reinterpret_cast<uint8_t *>(PyByteArray_AsString(output));
  auto *src=static_cast<const int16_t *>(p.buf);
  auto *mask=static_cast<const uint8_t *>(w.buf);
  auto h=w.shape[0],width=w.shape[1],stride=p.shape[1];
  Py_BEGIN_ALLOW_THREADS
  for (Py_ssize_t y=0;y<h;++y) for (Py_ssize_t x=0;x<width;++x) {
    auto index=y*width+x; dst[index]=0;
    if (!mask[index]) continue;
    for (const auto &pair:filters) {
      bool accepted=true;
      for (const auto &side:pair) {
        float response=0;
        for (const auto &g:side) {
          int total=0;
          for (auto offset:g.offsets) total+=src[y*stride+x+offset];
          response+=static_cast<float>(total)*g.weight;
        }
        if (response<7.0f) { accepted=false; break; }
      }
      if (accepted) { dst[index]=1; break; }
    }
  }
  Py_END_ALLOW_THREADS
  release(); return output;
}

static PyMethodDef methods[]={{"ridges",ridges,METH_VARARGS,"Evaluate tape candidates."},{nullptr,nullptr,0,nullptr}};
static PyModuleDef module={PyModuleDef_HEAD_INIT,"_tape_native",nullptr,-1,methods};
PyMODINIT_FUNC PyInit__tape_native() { return PyModule_Create(&module); }
