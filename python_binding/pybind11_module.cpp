#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <array>
#include <vector>
#include <string>
#include <stdexcept>

extern "C" {
#include "apriltag.h"
#include "apriltag_pose.h"
#include "tag36h11.h"
#include "tag36h10.h"
#include "tag25h9.h"
#include "tag16h5.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"
#include "tagCustom48h12.h"
}

namespace py = pybind11;

struct PoseResult {
    double error;
    std::array<double,9> R; // row-major
    std::array<double,3> t;
};

struct Detection {
    int id;
    int hamming;
    double decision_margin;
    std::array<double,2> center; // c
    std::array<std::array<double,2>,4> corners; // lb, rb, rt, lt
    std::array<double,9> H; // homography
    PoseResult pose(double tagsize, double fx, double fy, double cx, double cy) const {
        apriltag_detection_t det;
        memset(&det, 0, sizeof(det));
        det.id = id; det.hamming = hamming; det.decision_margin = (float)decision_margin;
        det.c[0] = center[0]; det.c[1] = center[1];
        for(int k=0;k<4;k++){ det.p[k][0]=corners[k][0]; det.p[k][1]=corners[k][1]; }
        det.H = matd_create_data(3,3,H.data());
        apriltag_detection_info_t info; info.det=&det; info.tagsize=tagsize; info.fx=fx; info.fy=fy; info.cx=cx; info.cy=cy;
        apriltag_pose_t pose_out; pose_out.R=nullptr; pose_out.t=nullptr;
        double err = estimate_tag_pose(&info, &pose_out);
        PoseResult out{}; out.error=err; out.R.fill(0); out.t.fill(0);
        if(pose_out.R){ for(int i=0;i<9;i++) out.R[i]=pose_out.R->data[i]; }
        if(pose_out.t){ for(int i=0;i<3;i++) out.t[i]=pose_out.t->data[i]; }
        if(pose_out.R) matd_destroy(pose_out.R);
        if(pose_out.t) matd_destroy(pose_out.t);
        matd_destroy(det.H);
        return out;
    }
};

struct Detector {
    apriltag_detector_t* td;
    apriltag_family_t* family;
    void (*destroy_family)(apriltag_family_t*);
    Detector(const std::string& family_name,
             int threads=1, int maxhamming=1, float decimate=2.0f, float blur=0.f,
             bool refine_edges=true, bool debug=false) : td(nullptr), family(nullptr), destroy_family(nullptr) {
    if(family_name.compare("tag36h11")==0) { family = tag36h11_create(); destroy_family = tag36h11_destroy; }
    else if(family_name.compare("tag36h10")==0) { family = tag36h10_create(); destroy_family = tag36h10_destroy; }
    else if(family_name.compare("tag25h9")==0) { family = tag25h9_create(); destroy_family = tag25h9_destroy; }
    else if(family_name.compare("tag16h5")==0) { family = tag16h5_create(); destroy_family = tag16h5_destroy; }
    else if(family_name.compare("tagCircle21h7")==0) { family = tagCircle21h7_create(); destroy_family = tagCircle21h7_destroy; }
    else if(family_name.compare("tagCircle49h12")==0) { family = tagCircle49h12_create(); destroy_family = tagCircle49h12_destroy; }
    else if(family_name.compare("tagStandard41h12")==0) { family = tagStandard41h12_create(); destroy_family = tagStandard41h12_destroy; }
    else if(family_name.compare("tagStandard52h13")==0) { family = tagStandard52h13_create(); destroy_family = tagStandard52h13_destroy; }
    else if(family_name.compare("tagCustom48h12")==0) { family = tagCustom48h12_create(); destroy_family = tagCustom48h12_destroy; }
        else throw std::runtime_error(std::string("Unknown tag family: ")+family_name);
        td = apriltag_detector_create();
        if(!td) throw std::runtime_error("apriltag_detector_create failed");
        apriltag_detector_add_family_bits(td, family, maxhamming);
        td->nthreads = threads;
        td->quad_decimate = decimate;
        td->quad_sigma = blur;
        td->refine_edges = refine_edges;
        td->debug = debug;
    }
    ~Detector(){
        if(td) apriltag_detector_destroy(td);
        if(family && destroy_family) destroy_family(family);
    }
    std::vector<Detection> detect(py::array_t<uint8_t, py::array::c_style | py::array::forcecast> img){
        if(img.ndim()!=2) throw std::runtime_error("Expect grayscale 2D uint8 image");
        // Build a lightweight image struct matching layout
        image_u8_t im_struct = { (int32_t)img.shape(1), (int32_t)img.shape(0), (int32_t)img.strides(0), (uint8_t*)img.data() };
        zarray_t* detections = apriltag_detector_detect(td, &im_struct);
        std::vector<Detection> out; out.reserve(zarray_size(detections));
        for(int i=0;i<zarray_size(detections);i++){
            apriltag_detection_t* det; zarray_get(detections,i,&det);
            Detection d; d.id=det->id; d.hamming=det->hamming; d.decision_margin=det->decision_margin; d.center[0]=det->c[0]; d.center[1]=det->c[1];
            for(int k=0;k<4;k++){ d.corners[k][0]=det->p[k][0]; d.corners[k][1]=det->p[k][1]; }
            if(det->H && det->H->nrows==3 && det->H->ncols==3){ for(int k=0;k<9;k++) d.H[k]=det->H->data[k]; }
            out.push_back(d);
        }
        apriltag_detections_destroy(detections);
        return out;
    }
};

PYBIND11_MODULE(apriltag, m) {
    m.doc() = "pybind11-based extended apriltag binding including pose estimation";
    py::class_<PoseResult>(m, "PoseResult")
        .def_readonly("error", &PoseResult::error)
        .def_property_readonly("R", [](const PoseResult& p){ return py::array_t<double>({3,3}, p.R.data()); })
        .def_property_readonly("t", [](const PoseResult& p){ return py::array_t<double>({3}, p.t.data()); });
    py::class_<Detection>(m, "Detection")
        .def_readonly("id", &Detection::id)
        .def_readonly("hamming", &Detection::hamming)
        .def_readonly("decision_margin", &Detection::decision_margin)
        .def_readonly("center", &Detection::center)
        .def_readonly("corners", &Detection::corners)
        .def("pose", &Detection::pose, py::arg("tagsize"), py::arg("fx"), py::arg("fy"), py::arg("cx"), py::arg("cy"));
    py::class_<Detector>(m, "Detector")
        .def(py::init<const std::string&, int,int,float,float,bool,bool>(), py::arg("family"), py::arg("threads")=1, py::arg("maxhamming")=1, py::arg("decimate")=2.0f, py::arg("blur")=0.f, py::arg("refine_edges")=true, py::arg("debug")=false)
        .def("detect", &Detector::detect, py::arg("image"));
}
