#define MJ_STATIC
#include <mujoco/mujoco.h>

#include <dlfcn.h>

#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

class MujocoApi {
 public:
  static MujocoApi& instance() {
    static MujocoApi inst;
    return inst;
  }

  decltype(&::mj_loadXML) fn_mj_loadXML{nullptr};
  decltype(&::mj_parseXML) fn_mj_parseXML{nullptr};
  decltype(&::mj_compile) fn_mj_compile{nullptr};
  decltype(&::mj_deleteSpec) fn_mj_deleteSpec{nullptr};
  decltype(&::mj_deleteModel) fn_mj_deleteModel{nullptr};
  decltype(&::mj_makeData) fn_mj_makeData{nullptr};
  decltype(&::mj_deleteData) fn_mj_deleteData{nullptr};
  decltype(&::mj_forward) fn_mj_forward{nullptr};
  decltype(&::mj_step) fn_mj_step{nullptr};
  decltype(&::mj_resetData) fn_mj_resetData{nullptr};
  decltype(&::mj_name2id) fn_mj_name2id{nullptr};
  decltype(&::mj_id2name) fn_mj_id2name{nullptr};
  decltype(&::mju_mat2Quat) fn_mju_mat2Quat{nullptr};

  decltype(&::mjs_findBody) fn_mjs_findBody{nullptr};
  decltype(&::mjs_firstChild) fn_mjs_firstChild{nullptr};
  decltype(&::mjs_nextChild) fn_mjs_nextChild{nullptr};
  decltype(&::mjs_asGeom) fn_mjs_asGeom{nullptr};
  decltype(&::mjs_addFrame) fn_mjs_addFrame{nullptr};
  decltype(&::mjs_attach) fn_mjs_attach{nullptr};
  decltype(&::mjs_getError) fn_mjs_getError{nullptr};

  decltype(&::mjv_defaultCamera) fn_mjv_defaultCamera{nullptr};
  decltype(&::mjv_defaultOption) fn_mjv_defaultOption{nullptr};
  decltype(&::mjv_defaultScene) fn_mjv_defaultScene{nullptr};
  decltype(&::mjv_makeScene) fn_mjv_makeScene{nullptr};
  decltype(&::mjv_freeScene) fn_mjv_freeScene{nullptr};
  decltype(&::mjv_updateScene) fn_mjv_updateScene{nullptr};
  decltype(&::mjv_select) fn_mjv_select{nullptr};
  decltype(&::mjv_initGeom) fn_mjv_initGeom{nullptr};
  decltype(&::mjv_connector) fn_mjv_connector{nullptr};
  decltype(&::mjv_moveCamera) fn_mjv_moveCamera{nullptr};

  decltype(&::mjr_defaultContext) fn_mjr_defaultContext{nullptr};
  decltype(&::mjr_makeContext) fn_mjr_makeContext{nullptr};
  decltype(&::mjr_freeContext) fn_mjr_freeContext{nullptr};
  decltype(&::mjr_render) fn_mjr_render{nullptr};
  decltype(&::mjr_overlay) fn_mjr_overlay{nullptr};
  decltype(&::mjr_readPixels) fn_mjr_readPixels{nullptr};

 private:
  MujocoApi() {
    std::vector<std::string> candidates;
    if (const char* env_root = std::getenv("MUJOCO_ROOT"); env_root && env_root[0] != '\0') {
      candidates.emplace_back(std::string(env_root) + "/lib/libmujoco.so");
    }
#ifdef MJNAV_MUJOCO_LIB_PATH
    if (std::string(MJNAV_MUJOCO_LIB_PATH)[0] != '\0') {
      candidates.emplace_back(MJNAV_MUJOCO_LIB_PATH);
    }
#endif
    candidates.emplace_back("libmujoco.so");

    int flags = RTLD_NOW | RTLD_LOCAL;
#ifdef RTLD_DEEPBIND
    // Isolate MuJoCo's internal tinyxml2 (v11) from ROS 2 FastDDS's libtinyxml2.so.10.
    flags |= RTLD_DEEPBIND;
#endif

    std::string errors;
    for (const auto& path : candidates) {
      dlerror();
      handle_ = dlopen(path.c_str(), flags);
      if (handle_) break;
      const char* err = dlerror();
      errors += path + ": " + (err ? err : "unknown") + "; ";
    }
    if (!handle_) {
      throw std::runtime_error("Failed to dlopen libmujoco.so: " + errors);
    }

    loadSym(fn_mj_loadXML, "mj_loadXML");
    loadSym(fn_mj_parseXML, "mj_parseXML");
    loadSym(fn_mj_compile, "mj_compile");
    loadSym(fn_mj_deleteSpec, "mj_deleteSpec");
    loadSym(fn_mj_deleteModel, "mj_deleteModel");
    loadSym(fn_mj_makeData, "mj_makeData");
    loadSym(fn_mj_deleteData, "mj_deleteData");
    loadSym(fn_mj_forward, "mj_forward");
    loadSym(fn_mj_step, "mj_step");
    loadSym(fn_mj_resetData, "mj_resetData");
    loadSym(fn_mj_name2id, "mj_name2id");
    loadSym(fn_mj_id2name, "mj_id2name");
    loadSym(fn_mju_mat2Quat, "mju_mat2Quat");

    loadSym(fn_mjs_findBody, "mjs_findBody");
    loadSym(fn_mjs_firstChild, "mjs_firstChild");
    loadSym(fn_mjs_nextChild, "mjs_nextChild");
    loadSym(fn_mjs_asGeom, "mjs_asGeom");
    loadSym(fn_mjs_addFrame, "mjs_addFrame");
    loadSym(fn_mjs_attach, "mjs_attach");
    loadSym(fn_mjs_getError, "mjs_getError");

    loadSym(fn_mjv_defaultCamera, "mjv_defaultCamera");
    loadSym(fn_mjv_defaultOption, "mjv_defaultOption");
    loadSym(fn_mjv_defaultScene, "mjv_defaultScene");
    loadSym(fn_mjv_makeScene, "mjv_makeScene");
    loadSym(fn_mjv_freeScene, "mjv_freeScene");
    loadSym(fn_mjv_updateScene, "mjv_updateScene");
    loadSym(fn_mjv_select, "mjv_select");
    loadSym(fn_mjv_initGeom, "mjv_initGeom");
    loadSym(fn_mjv_connector, "mjv_connector");
    loadSym(fn_mjv_moveCamera, "mjv_moveCamera");

    loadSym(fn_mjr_defaultContext, "mjr_defaultContext");
    loadSym(fn_mjr_makeContext, "mjr_makeContext");
    loadSym(fn_mjr_freeContext, "mjr_freeContext");
    loadSym(fn_mjr_render, "mjr_render");
    loadSym(fn_mjr_overlay, "mjr_overlay");
    loadSym(fn_mjr_readPixels, "mjr_readPixels");
  }

  template <typename FnPtr>
  void loadSym(FnPtr& dst, const char* name) {
    dlerror();
    void* sym = dlsym(handle_, name);
    const char* err = dlerror();
    if (!sym || err) {
      throw std::runtime_error(std::string("dlsym failed for '") + name + "': " +
                               (err ? err : "null symbol"));
    }
    dst = reinterpret_cast<FnPtr>(sym);
  }

  // Intentionally not calling dlclose() on exit so static destructors remain safe.
  void* handle_{nullptr};
};

}  // namespace

extern "C" {

mjModel* mj_loadXML(const char* filename, const mjVFS* vfs, char* error, int error_sz) {
  return MujocoApi::instance().fn_mj_loadXML(filename, vfs, error, error_sz);
}

mjSpec* mj_parseXML(const char* filename, const mjVFS* vfs, char* error, int error_sz) {
  return MujocoApi::instance().fn_mj_parseXML(filename, vfs, error, error_sz);
}

mjModel* mj_compile(mjSpec* s, const mjVFS* vfs) {
  return MujocoApi::instance().fn_mj_compile(s, vfs);
}

void mj_deleteSpec(mjSpec* s) { MujocoApi::instance().fn_mj_deleteSpec(s); }

void mj_deleteModel(mjModel* m) { MujocoApi::instance().fn_mj_deleteModel(m); }

mjData* mj_makeData(const mjModel* m) { return MujocoApi::instance().fn_mj_makeData(m); }

void mj_deleteData(mjData* d) { MujocoApi::instance().fn_mj_deleteData(d); }

void mj_forward(const mjModel* m, mjData* d) { MujocoApi::instance().fn_mj_forward(m, d); }

void mj_step(const mjModel* m, mjData* d) { MujocoApi::instance().fn_mj_step(m, d); }

void mj_resetData(const mjModel* m, mjData* d) { MujocoApi::instance().fn_mj_resetData(m, d); }

int mj_name2id(const mjModel* m, int type, const char* name) {
  return MujocoApi::instance().fn_mj_name2id(m, type, name);
}

const char* mj_id2name(const mjModel* m, int type, int id) {
  return MujocoApi::instance().fn_mj_id2name(m, type, id);
}

void mju_mat2Quat(mjtNum quat[4], const mjtNum mat[9]) {
  MujocoApi::instance().fn_mju_mat2Quat(quat, mat);
}

mjsBody* mjs_findBody(mjSpec* s, const char* name) {
  return MujocoApi::instance().fn_mjs_findBody(s, name);
}

mjsElement* mjs_firstChild(mjsBody* body, mjtObj type, int recurse) {
  return MujocoApi::instance().fn_mjs_firstChild(body, type, recurse);
}

mjsElement* mjs_nextChild(mjsBody* body, mjsElement* child, int recurse) {
  return MujocoApi::instance().fn_mjs_nextChild(body, child, recurse);
}

mjsGeom* mjs_asGeom(mjsElement* element) {
  return MujocoApi::instance().fn_mjs_asGeom(element);
}

mjsFrame* mjs_addFrame(mjsBody* body, mjsFrame* parentframe) {
  return MujocoApi::instance().fn_mjs_addFrame(body, parentframe);
}

mjsElement* mjs_attach(mjsElement* parent,
                       const mjsElement* child,
                       const char* prefix,
                       const char* suffix) {
  return MujocoApi::instance().fn_mjs_attach(parent, child, prefix, suffix);
}

const char* mjs_getError(mjSpec* s) { return MujocoApi::instance().fn_mjs_getError(s); }

void mjv_defaultCamera(mjvCamera* cam) { MujocoApi::instance().fn_mjv_defaultCamera(cam); }

void mjv_defaultOption(mjvOption* opt) { MujocoApi::instance().fn_mjv_defaultOption(opt); }

void mjv_defaultScene(mjvScene* scn) { MujocoApi::instance().fn_mjv_defaultScene(scn); }

void mjv_makeScene(const mjModel* m, mjvScene* scn, int maxgeom) {
  MujocoApi::instance().fn_mjv_makeScene(m, scn, maxgeom);
}

void mjv_freeScene(mjvScene* scn) { MujocoApi::instance().fn_mjv_freeScene(scn); }

void mjv_updateScene(const mjModel* m,
                     mjData* d,
                     const mjvOption* opt,
                     const mjvPerturb* pert,
                     mjvCamera* cam,
                     int catmask,
                     mjvScene* scn) {
  MujocoApi::instance().fn_mjv_updateScene(m, d, opt, pert, cam, catmask, scn);
}

int mjv_select(const mjModel* m,
               const mjData* d,
               const mjvOption* vopt,
               mjtNum aspectratio,
               mjtNum relx,
               mjtNum rely,
               const mjvScene* scn,
               mjtNum selpnt[3],
               int geomid[1],
               int flexid[1],
               int skinid[1]) {
  return MujocoApi::instance().fn_mjv_select(m, d, vopt, aspectratio, relx, rely, scn, selpnt,
                                             geomid, flexid, skinid);
}

void mjv_initGeom(mjvGeom* geom,
                  int type,
                  const mjtNum size[3],
                  const mjtNum pos[3],
                  const mjtNum mat[9],
                  const float rgba[4]) {
  MujocoApi::instance().fn_mjv_initGeom(geom, type, size, pos, mat, rgba);
}

void mjv_connector(
    mjvGeom* geom, int type, mjtNum width, const mjtNum from[3], const mjtNum to[3]) {
  MujocoApi::instance().fn_mjv_connector(geom, type, width, from, to);
}

void mjv_moveCamera(const mjModel* m,
                    int action,
                    mjtNum reldx,
                    mjtNum reldy,
                    const mjvScene* scn,
                    mjvCamera* cam) {
  MujocoApi::instance().fn_mjv_moveCamera(m, action, reldx, reldy, scn, cam);
}

void mjr_defaultContext(mjrContext* con) { MujocoApi::instance().fn_mjr_defaultContext(con); }

void mjr_makeContext(const mjModel* m, mjrContext* con, int fontscale) {
  MujocoApi::instance().fn_mjr_makeContext(m, con, fontscale);
}

void mjr_freeContext(mjrContext* con) { MujocoApi::instance().fn_mjr_freeContext(con); }

void mjr_render(mjrRect viewport, mjvScene* scn, const mjrContext* con) {
  MujocoApi::instance().fn_mjr_render(viewport, scn, con);
}

void mjr_overlay(int font,
                 int gridpos,
                 mjrRect viewport,
                 const char* overlay,
                 const char* overlay2,
                 const mjrContext* con) {
  MujocoApi::instance().fn_mjr_overlay(font, gridpos, viewport, overlay, overlay2, con);
}

void mjr_readPixels(unsigned char* rgb, float* depth, mjrRect viewport, const mjrContext* con) {
  MujocoApi::instance().fn_mjr_readPixels(rgb, depth, viewport, con);
}

}  // extern "C"
