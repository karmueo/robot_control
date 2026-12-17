#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include "port_worker.hpp"
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"

#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <mutex>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <system_error>
#include <unistd.h>
#include <vector>

namespace {

using unitree_gripper::ExchangeReply;
using unitree_gripper::IMotorTransport;
using unitree_gripper::PortSnapshot;
using unitree_gripper::PortWorker;
using unitree_gripper::ProbeResult;

class ScopedGilRelease {
public:
    ScopedGilRelease() : state_(PyEval_SaveThread()) {}
    ~ScopedGilRelease() { PyEval_RestoreThread(state_); }

    ScopedGilRelease(const ScopedGilRelease&) = delete;
    ScopedGilRelease& operator=(const ScopedGilRelease&) = delete;

private:
    PyThreadState* state_;
};

class SdkSerialTransport final : public IMotorTransport {
public:
    SdkSerialTransport(const std::string& port_path, size_t timeout_us)
        : gear_ratio_(queryGearRatio(MotorType::M4010)),
          brake_mode_(queryMotorMode(MotorType::M4010, MotorMode::BRAKE)),
          foc_mode_(queryMotorMode(MotorType::M4010, MotorMode::FOC)) {
        if (!std::isfinite(gear_ratio_) || gear_ratio_ <= 0.0f) {
            throw std::runtime_error("SDK 返回了无效的 M4010 减速比");
        }
        serial_ = std::make_unique<SerialPort>(
            port_path, 16, 4000000, timeout_us, BlockYN::NO);
    }

    ~SdkSerialTransport() override {
        close();
    }

    float gear_ratio() const override { return gear_ratio_; }
    int brake_mode() const override { return brake_mode_; }
    int foc_mode() const override { return foc_mode_; }

    ExchangeReply exchange(
        int motor_id,
        int mode,
        float rotor_q,
        float rotor_dq,
        float rotor_tau,
        float rotor_kp,
        float rotor_kd,
        int timeout) override {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (!serial_) {
            throw std::runtime_error("串口已关闭");
        }
        MotorCmd cmd{};
        cmd.motorType = MotorType::M4010;
        cmd.id = static_cast<unsigned short>(motor_id);
        cmd.mode = static_cast<unsigned short>(mode);
        cmd.q = rotor_q;
        cmd.dq = rotor_dq;
        cmd.tau = rotor_tau;
        cmd.kp = rotor_kp;
        cmd.kd = rotor_kd;
        cmd.timeout = static_cast<unsigned short>(timeout);
        cmd.Res = {};
        cmd.res = 0;

        MotorData state{};
        state.motorType = MotorType::M4010;
        if (!serial_->sendRecv(&cmd, &state)) {
            return {};
        }
        return ExchangeReply{
            true,
            static_cast<int>(state.motor_id),
            static_cast<int>(state.mode),
            state.q,
            state.dq,
            state.tau,
            state.merror,
        };
    }

    void close() noexcept override {
        std::lock_guard<std::mutex> lock(io_mutex_);
        serial_.reset();
    }

private:
    std::mutex io_mutex_;
    std::unique_ptr<SerialPort> serial_;
    float gear_ratio_;
    int brake_mode_;
    int foc_mode_;
};

std::string fetch_python_error() {
    PyObject *type = nullptr, *value = nullptr, *traceback = nullptr;
    PyErr_Fetch(&type, &value, &traceback);
    PyErr_NormalizeException(&type, &value, &traceback);
    std::string message = "Python transport error";
    if (value) {
        PyObject* str_obj = PyObject_Str(value);
        if (str_obj) {
            const char* utf8 = PyUnicode_AsUTF8(str_obj);
            if (utf8 && *utf8) {
                message = utf8;
            }
            Py_DECREF(str_obj);
        }
    }
    Py_XDECREF(type);
    Py_XDECREF(value);
    Py_XDECREF(traceback);
    return message;
}

class PyTransportAdapter final : public IMotorTransport {
public:
    explicit PyTransportAdapter(PyObject* obj) : obj_(obj) {
        if (!obj_) {
            throw std::invalid_argument("transport 不能为空");
        }
        Py_INCREF(obj_);
        gear_ratio_ = read_float_attr("gear_ratio");
        if (!std::isfinite(gear_ratio_) || gear_ratio_ <= 0.0f) {
            Py_DECREF(obj_);
            obj_ = nullptr;
            throw std::runtime_error("transport.gear_ratio 必须是大于零的有限数值");
        }
        brake_mode_ = read_int_attr("brake_mode");
        foc_mode_ = read_int_attr("foc_mode");
    }

    ~PyTransportAdapter() override {
        release_ref();
    }

    float gear_ratio() const override { return gear_ratio_; }
    int brake_mode() const override { return brake_mode_; }
    int foc_mode() const override { return foc_mode_; }

    ExchangeReply exchange(
        int motor_id,
        int mode,
        float rotor_q,
        float rotor_dq,
        float rotor_tau,
        float rotor_kp,
        float rotor_kd,
        int timeout) override {
        if (!Py_IsInitialized()) {
            throw std::runtime_error("Python 解释器已退出");
        }
        PyGILState_STATE gstate = PyGILState_Ensure();
        ExchangeReply reply{};
        std::string error_msg;
        if (!obj_) {
            PyGILState_Release(gstate);
            throw std::runtime_error("模拟串口已关闭");
        }
        PyObject* result = PyObject_CallMethod(
            obj_,
            "exchange",
            "iidddddi",
            motor_id,
            mode,
            static_cast<double>(rotor_q),
            static_cast<double>(rotor_dq),
            static_cast<double>(rotor_tau),
            static_cast<double>(rotor_kp),
            static_cast<double>(rotor_kd),
            timeout);
        if (!result) {
            error_msg = fetch_python_error();
            PyGILState_Release(gstate);
            throw std::runtime_error(error_msg);
        }

        int ok_flag = 0;
        double q = 0.0, dq = 0.0, tau = 0.0;
        if (!PyArg_ParseTuple(
                result,
                "piidddi",
                &ok_flag,
                &reply.motor_id,
                &reply.mode,
                &q,
                &dq,
                &tau,
                &reply.merror)) {
            error_msg = fetch_python_error();
            Py_DECREF(result);
            PyGILState_Release(gstate);
            throw std::runtime_error("transport.exchange 返回格式错误: " + error_msg);
        }
        reply.ok = (ok_flag != 0);
        reply.q = static_cast<float>(q);
        reply.dq = static_cast<float>(dq);
        reply.tau = static_cast<float>(tau);
        Py_DECREF(result);
        PyGILState_Release(gstate);
        return reply;
    }

    void close() noexcept override {
        if (!Py_IsInitialized()) {
            obj_ = nullptr;
            return;
        }
        PyGILState_STATE gstate = PyGILState_Ensure();
        if (obj_) {
            if (PyObject_HasAttrString(obj_, "close")) {
                PyObject* ret = PyObject_CallMethod(obj_, "close", nullptr);
                if (!ret) {
                    PyErr_Clear();
                } else {
                    Py_DECREF(ret);
                }
            }
            Py_DECREF(obj_);
            obj_ = nullptr;
        }
        PyGILState_Release(gstate);
    }

    void release_ref() noexcept {
        if (!Py_IsInitialized()) {
            obj_ = nullptr;
            return;
        }
        if (obj_) {
            PyGILState_STATE gstate = PyGILState_Ensure();
            Py_XDECREF(obj_);
            obj_ = nullptr;
            PyGILState_Release(gstate);
        }
    }

private:
    float read_float_attr(const char* name) {
        PyObject* attr = PyObject_GetAttrString(obj_, name);
        if (!attr) {
            throw std::runtime_error(fetch_python_error());
        }
        const double val = PyFloat_AsDouble(attr);
        Py_DECREF(attr);
        if (PyErr_Occurred()) {
            throw std::runtime_error(fetch_python_error());
        }
        return static_cast<float>(val);
    }

    int read_int_attr(const char* name) {
        PyObject* attr = PyObject_GetAttrString(obj_, name);
        if (!attr) {
            throw std::runtime_error(fetch_python_error());
        }
        const long val = PyLong_AsLong(attr);
        Py_DECREF(attr);
        if (PyErr_Occurred()) {
            throw std::runtime_error(fetch_python_error());
        }
        return static_cast<int>(val);
    }

    PyObject* obj_ = nullptr;
    float gear_ratio_ = 1.0f;
    int brake_mode_ = 0;
    int foc_mode_ = 1;
};

struct PySdkTransportObject {
    PyObject_HEAD
    std::shared_ptr<IMotorTransport> transport;
};

struct PyPortWorkerObject {
    PyObject_HEAD
    PortWorker* worker;
};

extern PyTypeObject PySdkTransportType;
extern PyTypeObject PyPortWorkerType;

std::shared_ptr<IMotorTransport> extract_transport(PyObject* obj) {
    if (PyObject_TypeCheck(obj, &PySdkTransportType)) {
        auto* sdk_obj = reinterpret_cast<PySdkTransportObject*>(obj);
        if (!sdk_obj->transport) {
            throw std::runtime_error("SdkTransport 未初始化或已关闭");
        }
        return sdk_obj->transport;
    }
    return std::make_shared<PyTransportAdapter>(obj);
}

PyObject* snapshot_to_py(const PortSnapshot& snap) {
    PyObject* motors_dict = PyDict_New();
    if (!motors_dict) {
        return nullptr;
    }
    for (const auto& m : snap.motors) {
        PyObject* key = PyLong_FromLong(m.motor_id);
        PyObject* info = Py_BuildValue(
            "{s:O,s:K,s:d,s:d,s:d,s:d,s:i,s:O,s:s,s:s}",
            "valid", m.feedback_valid ? Py_True : Py_False,
            "epoch", static_cast<unsigned long long>(m.feedback_epoch),
            "position", static_cast<double>(m.position),
            "velocity", static_cast<double>(m.velocity),
            "torque", static_cast<double>(m.torque),
            "timestamp_s", m.timestamp_s,
            "mode", m.mode,
            "entered_foc", m.entered_foc ? Py_True : Py_False,
            "fault_reason", m.fault_reason.c_str(),
            "unconfirmed_brake_reason", m.unconfirmed_brake_reason.c_str());
        if (!key || !info || PyDict_SetItem(motors_dict, key, info) != 0) {
            Py_XDECREF(key);
            Py_XDECREF(info);
            Py_DECREF(motors_dict);
            return nullptr;
        }
        Py_DECREF(key);
        Py_DECREF(info);
    }

    PyObject* root = Py_BuildValue(
        "{s:s,s:s,s:O}",
        "port_name", snap.port_name.c_str(),
        "port_error", snap.port_error.c_str(),
        "motors", motors_dict);
    Py_DECREF(motors_dict);
    return root;
}

// --- SdkTransport Python 类型 ---

PyObject* SdkTransport_new(PyTypeObject* type, PyObject*, PyObject*) {
    auto* self = reinterpret_cast<PySdkTransportObject*>(type->tp_alloc(type, 0));
    if (self) {
        new (&self->transport) std::shared_ptr<IMotorTransport>();
    }
    return reinterpret_cast<PyObject*>(self);
}

int SdkTransport_init(PySdkTransportObject* self, PyObject* args, PyObject* kwds) {
    static char* kwlist[] = {
        const_cast<char*>("port_path"),
        const_cast<char*>("timeout_us"),
        nullptr,
    };
    const char* port_path = nullptr;
    unsigned long timeout_us = 20000;
    if (!PyArg_ParseTupleAndKeywords(args, kwds, "s|k", kwlist, &port_path, &timeout_us)) {
        return -1;
    }
    try {
        std::shared_ptr<IMotorTransport> created;
        {
            ScopedGilRelease release;
            created = std::make_shared<SdkSerialTransport>(port_path, static_cast<size_t>(timeout_us));
        }
        self->transport = std::move(created);
        return 0;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_OSError, exc.what());
        return -1;
    }
}

void SdkTransport_dealloc(PySdkTransportObject* self) {
    if (self->transport) {
        std::shared_ptr<IMotorTransport> moved = std::move(self->transport);
        Py_BEGIN_ALLOW_THREADS
        moved.reset();
        Py_END_ALLOW_THREADS
    }
    self->transport.~shared_ptr();
    Py_TYPE(self)->tp_free(reinterpret_cast<PyObject*>(self));
}

PyObject* SdkTransport_exchange(PySdkTransportObject* self, PyObject* args) {
    int motor_id = 0, mode = 0, timeout = 0;
    double q = 0.0, dq = 0.0, tau = 0.0, kp = 0.0, kd = 0.0;
    if (!PyArg_ParseTuple(args, "iidddddi", &motor_id, &mode, &q, &dq, &tau, &kp, &kd, &timeout)) {
        return nullptr;
    }
    if (!self->transport) {
        PyErr_SetString(PyExc_RuntimeError, "SdkTransport 已关闭");
        return nullptr;
    }
    ExchangeReply reply{};
    try {
        std::shared_ptr<IMotorTransport> t = self->transport;
        ScopedGilRelease release;
        reply = t->exchange(
            motor_id, mode,
            static_cast<float>(q), static_cast<float>(dq), static_cast<float>(tau),
            static_cast<float>(kp), static_cast<float>(kd), timeout);
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_OSError, exc.what());
        return nullptr;
    }
    return Py_BuildValue(
        "(Oiidddi)",
        reply.ok ? Py_True : Py_False,
        reply.motor_id,
        reply.mode,
        static_cast<double>(reply.q),
        static_cast<double>(reply.dq),
        static_cast<double>(reply.tau),
        reply.merror);
}

PyObject* SdkTransport_close(PySdkTransportObject* self, PyObject*) {
    if (self->transport) {
        std::shared_ptr<IMotorTransport> t = self->transport;
        Py_BEGIN_ALLOW_THREADS
        t->close();
        Py_END_ALLOW_THREADS
    }
    Py_RETURN_NONE;
}

PyObject* SdkTransport_get_gear_ratio(PySdkTransportObject* self, void*) {
    if (!self->transport) {
        PyErr_SetString(PyExc_RuntimeError, "SdkTransport 已关闭");
        return nullptr;
    }
    return PyFloat_FromDouble(static_cast<double>(self->transport->gear_ratio()));
}

PyObject* SdkTransport_get_brake_mode(PySdkTransportObject* self, void*) {
    if (!self->transport) {
        PyErr_SetString(PyExc_RuntimeError, "SdkTransport 已关闭");
        return nullptr;
    }
    return PyLong_FromLong(self->transport->brake_mode());
}

PyObject* SdkTransport_get_foc_mode(PySdkTransportObject* self, void*) {
    if (!self->transport) {
        PyErr_SetString(PyExc_RuntimeError, "SdkTransport 已关闭");
        return nullptr;
    }
    return PyLong_FromLong(self->transport->foc_mode());
}

PyMethodDef SdkTransport_methods[] = {
    {"exchange", reinterpret_cast<PyCFunction>(SdkTransport_exchange), METH_VARARGS, "Exchange one motor command/reply."},
    {"close", reinterpret_cast<PyCFunction>(SdkTransport_close), METH_NOARGS, "Close serial transport."},
    {nullptr, nullptr, 0, nullptr},
};

PyGetSetDef SdkTransport_getset[] = {
    {"gear_ratio", reinterpret_cast<getter>(SdkTransport_get_gear_ratio), nullptr, nullptr, nullptr},
    {"brake_mode", reinterpret_cast<getter>(SdkTransport_get_brake_mode), nullptr, nullptr, nullptr},
    {"foc_mode", reinterpret_cast<getter>(SdkTransport_get_foc_mode), nullptr, nullptr, nullptr},
    {nullptr, nullptr, nullptr, nullptr, nullptr},
};

PyTypeObject PySdkTransportType = {
    PyVarObject_HEAD_INIT(nullptr, 0)
    "_motor_sdk.SdkTransport",
    sizeof(PySdkTransportObject),
    0,
    reinterpret_cast<destructor>(SdkTransport_dealloc),
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    Py_TPFLAGS_DEFAULT,
    "Unitree Motor SDK serial transport wrapper",
    0, 0, 0, 0, 0, 0,
    SdkTransport_methods,
    0,
    SdkTransport_getset,
    0, 0, 0, 0, 0,
    reinterpret_cast<initproc>(SdkTransport_init),
    0,
    SdkTransport_new,
};

// --- PortWorker Python 类型 ---

int PortWorker_init(PyPortWorkerObject* self, PyObject* args, PyObject* kwds) {
    static char* kwlist[] = {
        const_cast<char*>("port_name"),
        const_cast<char*>("transport"),
        const_cast<char*>("probed_motors"),
        const_cast<char*>("motor_ids"),
        const_cast<char*>("kp_out"),
        const_cast<char*>("kd_out"),
        const_cast<char*>("feedback_timeout_s"),
        const_cast<char*>("period_s"),
        const_cast<char*>("max_brake_attempts"),
        const_cast<char*>("lock_fd"),
        nullptr,
    };
    const char* port_name = nullptr;
    PyObject* transport_obj = nullptr;
    PyObject* probed_list = nullptr;
    PyObject* ids_list = nullptr;
    double kp_out = 5.0;
    double kd_out = 0.05;
    double feedback_timeout_s = 0.5;
    double period_s = 0.002;
    int max_brake_attempts = 3;
    int lock_fd = -1;
    if (!PyArg_ParseTupleAndKeywords(
            args, kwds, "sOOO|ddddii", kwlist,
            &port_name, &transport_obj, &probed_list, &ids_list,
            &kp_out, &kd_out, &feedback_timeout_s, &period_s,
            &max_brake_attempts, &lock_fd)) {
        return -1;
    }

    PyObject* probed_seq = PySequence_Fast(probed_list, "probed_motors 必须是序列");
    PyObject* ids_seq = PySequence_Fast(ids_list, "motor_ids 必须是序列");
    if (!probed_seq || !ids_seq) {
        Py_XDECREF(probed_seq);
        Py_XDECREF(ids_seq);
        return -1;
    }

    std::vector<ProbeResult> probed;
    std::vector<int> motor_ids;
    const Py_ssize_t n = PySequence_Fast_GET_SIZE(probed_seq);
    if (n != PySequence_Fast_GET_SIZE(ids_seq)) {
        Py_DECREF(probed_seq);
        Py_DECREF(ids_seq);
        PyErr_SetString(PyExc_ValueError, "probed_motors 与 motor_ids 长度不一致");
        return -1;
    }

    for (Py_ssize_t i = 0; i < n; ++i) {
        PyObject* item = PySequence_Fast_GET_ITEM(probed_seq, i);
        PyObject* id_item = PySequence_Fast_GET_ITEM(ids_seq, i);
        if (!PyDict_Check(item)) {
            Py_DECREF(probed_seq);
            Py_DECREF(ids_seq);
            PyErr_SetString(PyExc_TypeError, "probed_motors 元素必须是 dict");
            return -1;
        }
        const long mid = PyLong_AsLong(id_item);
        if (PyErr_Occurred()) {
            Py_DECREF(probed_seq);
            Py_DECREF(ids_seq);
            return -1;
        }
        motor_ids.push_back(static_cast<int>(mid));

        ProbeResult r;
        r.status = ProbeResult::Status::READY;
        PyObject* pos = PyDict_GetItemString(item, "position");
        PyObject* vel = PyDict_GetItemString(item, "velocity");
        PyObject* tau = PyDict_GetItemString(item, "torque");
        PyObject* ts = PyDict_GetItemString(item, "timestamp_s");
        r.output_q = pos ? static_cast<float>(PyFloat_AsDouble(pos)) : 0.0f;
        r.output_dq = vel ? static_cast<float>(PyFloat_AsDouble(vel)) : 0.0f;
        r.output_tau = tau ? static_cast<float>(PyFloat_AsDouble(tau)) : 0.0f;
        r.timestamp_s = ts ? PyFloat_AsDouble(ts) : unitree_gripper::ns_to_seconds(unitree_gripper::monotonic_now_ns());
        if (PyErr_Occurred()) {
            Py_DECREF(probed_seq);
            Py_DECREF(ids_seq);
            return -1;
        }
        probed.push_back(r);
    }
    Py_DECREF(probed_seq);
    Py_DECREF(ids_seq);

    try {
        auto transport = extract_transport(transport_obj);
        self->worker = new PortWorker(
            port_name,
            std::move(transport),
            probed,
            motor_ids,
            static_cast<float>(kp_out),
            static_cast<float>(kd_out),
            feedback_timeout_s,
            period_s,
            max_brake_attempts,
            lock_fd);
        return 0;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return -1;
    }
}

void PortWorker_dealloc(PyPortWorkerObject* self) {
    if (self->worker) {
        PortWorker* w = self->worker;
        self->worker = nullptr;
        Py_BEGIN_ALLOW_THREADS
        delete w;
        Py_END_ALLOW_THREADS
    }
    Py_TYPE(self)->tp_free(reinterpret_cast<PyObject*>(self));
}

PyObject* PortWorker_start(PyPortWorkerObject* self, PyObject*) {
    if (!self->worker) {
        PyErr_SetString(PyExc_RuntimeError, "PortWorker 未初始化");
        return nullptr;
    }
    self->worker->start();
    Py_RETURN_NONE;
}

PyObject* PortWorker_set_target(PyPortWorkerObject* self, PyObject* args) {
    int motor_id = 0;
    double output_q = 0.0;
    unsigned long long epoch = 0;
    if (!PyArg_ParseTuple(args, "id|K", &motor_id, &output_q, &epoch)) {
        return nullptr;
    }
    if (!self->worker) {
        PyErr_SetString(PyExc_RuntimeError, "PortWorker 未初始化");
        return nullptr;
    }
    const std::optional<uint64_t> expected_epoch = PyTuple_GET_SIZE(args) == 3
        ? std::optional<uint64_t>(epoch) : std::nullopt;
    self->worker->set_target(motor_id, static_cast<float>(output_q), expected_epoch);
    Py_RETURN_NONE;
}

PyObject* PortWorker_clear_target(PyPortWorkerObject* self, PyObject* args) {
    int motor_id = 0;
    if (!PyArg_ParseTuple(args, "i", &motor_id)) {
        return nullptr;
    }
    if (!self->worker) {
        PyErr_SetString(PyExc_RuntimeError, "PortWorker 未初始化");
        return nullptr;
    }
    self->worker->clear_target(motor_id);
    Py_RETURN_NONE;
}

PyObject* PortWorker_snapshot(PyPortWorkerObject* self, PyObject*) {
    if (!self->worker) {
        PyErr_SetString(PyExc_RuntimeError, "PortWorker 未初始化");
        return nullptr;
    }
    PortSnapshot snap = self->worker->snapshot();
    return snapshot_to_py(snap);
}

PyObject* PortWorker_is_running(PyPortWorkerObject* self, PyObject*) {
    if (!self->worker) {
        Py_RETURN_FALSE;
    }
    if (self->worker->is_running()) {
        Py_RETURN_TRUE;
    }
    Py_RETURN_FALSE;
}

PyObject* PortWorker_stop(PyPortWorkerObject* self, PyObject*) {
    if (!self->worker) {
        Py_RETURN_NONE;
    }
    PortWorker* w = self->worker;
    Py_BEGIN_ALLOW_THREADS
    w->request_stop();
    w->join_and_release();
    Py_END_ALLOW_THREADS
    PortSnapshot snap = w->snapshot();
    return snapshot_to_py(snap);
}

PyMethodDef PortWorker_methods[] = {
    {"start", reinterpret_cast<PyCFunction>(PortWorker_start), METH_NOARGS, "Start worker thread."},
    {"set_target", reinterpret_cast<PyCFunction>(PortWorker_set_target), METH_VARARGS, "Set target output position (rad)."},
    {"clear_target", reinterpret_cast<PyCFunction>(PortWorker_clear_target), METH_VARARGS, "Clear active target."},
    {"snapshot", reinterpret_cast<PyCFunction>(PortWorker_snapshot), METH_NOARGS, "Get latest motor feedback snapshot."},
    {"is_running", reinterpret_cast<PyCFunction>(PortWorker_is_running), METH_NOARGS, "Whether worker loop is active."},
    {"stop", reinterpret_cast<PyCFunction>(PortWorker_stop), METH_NOARGS, "Stop worker, brake active motors, and release port."},
    {nullptr, nullptr, 0, nullptr},
};

PyTypeObject PyPortWorkerType = {
    PyVarObject_HEAD_INIT(nullptr, 0)
    "_motor_sdk.PortWorker",
    sizeof(PyPortWorkerObject),
    0,
    reinterpret_cast<destructor>(PortWorker_dealloc),
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    Py_TPFLAGS_DEFAULT,
    "Per-port serial motor worker thread",
    0, 0, 0, 0, 0, 0,
    PortWorker_methods,
    0, 0, 0, 0, 0, 0, 0,
    reinterpret_cast<initproc>(PortWorker_init),
    0,
    PyType_GenericNew,
};

// --- 模块级函数 ---

PyObject* py_query_gear_ratio(PyObject*, PyObject*) {
    const float g = queryGearRatio(MotorType::M4010);
    return PyFloat_FromDouble(static_cast<double>(g));
}

PyObject* py_query_motor_modes(PyObject*, PyObject*) {
    return Py_BuildValue(
        "{s:i,s:i,s:i}",
        "brake", queryMotorMode(MotorType::M4010, MotorMode::BRAKE),
        "foc", queryMotorMode(MotorType::M4010, MotorMode::FOC),
        "calibrate", queryMotorMode(MotorType::M4010, MotorMode::CALIBRATE));
}

PyObject* py_acquire_port_lock(PyObject*, PyObject* args) {
    const char* path = nullptr;
    if (!PyArg_ParseTuple(args, "s", &path)) {
        return nullptr;
    }
    const int fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        const std::string msg = "无法打开串口 " + std::string(path) + ": " +
                                std::system_error(errno, std::generic_category()).what();
        PyErr_SetString(PyExc_OSError, msg.c_str());
        return nullptr;
    }
    if (!::isatty(fd)) {
        ::close(fd);
        const std::string msg = "指定路径不是串口 " + std::string(path);
        PyErr_SetString(PyExc_RuntimeError, msg.c_str());
        return nullptr;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        const int err = errno;
        ::close(fd);
        if (err == EWOULDBLOCK || err == EAGAIN) {
            const std::string msg = "串口已被占用 " + std::string(path);
            PyErr_SetString(PyExc_BlockingIOError, msg.c_str());
            return nullptr;
        }
        const std::string msg = "无法锁定串口 " + std::string(path) + ": " +
                                std::system_error(err, std::generic_category()).what();
        PyErr_SetString(PyExc_OSError, msg.c_str());
        return nullptr;
    }
    return PyLong_FromLong(fd);
}

PyObject* py_release_port_lock(PyObject*, PyObject* args) {
    int fd = -1;
    if (!PyArg_ParseTuple(args, "i", &fd)) {
        return nullptr;
    }
    if (fd >= 0) {
        ::close(fd);
    }
    Py_RETURN_NONE;
}

// SDK 没有日志回调。模块初始化时安装一次转发器，探测期间不再切换全局 rdbuf。
// 不设置 put area，确保单字符和整段写入都按调用线程选择目标。
thread_local std::streambuf* probe_buffer = nullptr;

class SdkOutputRouter final : public std::streambuf {
public:
    SdkOutputRouter() : original_(std::cout.rdbuf()) { std::cout.rdbuf(this); }
    ~SdkOutputRouter() override {
        if (std::cout.rdbuf() == this) {
            std::cout.rdbuf(original_);
        }
    }

private:
    std::streambuf* target() const { return probe_buffer ? probe_buffer : original_; }

    int_type overflow(int_type ch) override {
        if (traits_type::eq_int_type(ch, traits_type::eof())) {
            return traits_type::not_eof(ch);
        }
        return target()->sputc(traits_type::to_char_type(ch));
    }

    std::streamsize xsputn(const char* text, std::streamsize size) override {
        return target()->sputn(text, size);
    }

    int sync() override { return target()->pubsync(); }

    std::streambuf* original_;
};

class ProbeOutput {
public:
    ProbeOutput() : previous_(probe_buffer) { probe_buffer = buffer_.rdbuf(); }
    ~ProbeOutput() { probe_buffer = previous_; }
    ProbeOutput(const ProbeOutput&) = delete;
    ProbeOutput& operator=(const ProbeOutput&) = delete;

    void replay(int motor_id) {
        probe_buffer = previous_;
        const std::string no_reply =
            "[WARNING] motor id=" + std::to_string(motor_id) + " does not reply";
        std::string line;
        while (std::getline(buffer_, line)) {
            if (line != "[WARNING] SerialPort::recv, unblock version, wait time out" &&
                line != no_reply) {
                std::cout << line << std::endl;
            }
        }
    }

private:
    std::stringstream buffer_;
    std::streambuf* previous_;
};

PyObject* py_probe_motor(PyObject*, PyObject* args, PyObject* kwds) {
    static char* kwlist[] = {
        const_cast<char*>("transport"),
        const_cast<char*>("motor_id"),
        const_cast<char*>("wake_sleep_us"),
        nullptr,
    };
    PyObject* transport_obj = nullptr;
    int motor_id = 0;
    int wake_sleep_us = 2000;
    if (!PyArg_ParseTupleAndKeywords(
            args, kwds, "Oi|i", kwlist, &transport_obj, &motor_id, &wake_sleep_us)) {
        return nullptr;
    }
    ProbeResult result;
    try {
        std::shared_ptr<IMotorTransport> t = extract_transport(transport_obj);
        const bool release_gil = PyObject_TypeCheck(transport_obj, &PySdkTransportType) != 0;
        if (release_gil) {
            ScopedGilRelease release;
            ProbeOutput output;
            result = unitree_gripper::probe_motor_on_transport(*t, motor_id, wake_sleep_us);
            output.replay(motor_id);
        } else {
            result = unitree_gripper::probe_motor_on_transport(*t, motor_id, wake_sleep_us);
        }
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return nullptr;
    }

    const char* status_str = "absent";
    if (result.status == ProbeResult::Status::READY) {
        status_str = "ready";
    } else if (result.status == ProbeResult::Status::FAULT) {
        status_str = "fault";
    }
    return Py_BuildValue(
        "{s:s,s:d,s:d,s:d,s:d,s:s}",
        "status", status_str,
        "position", static_cast<double>(result.output_q),
        "velocity", static_cast<double>(result.output_dq),
        "torque", static_cast<double>(result.output_tau),
        "timestamp_s", result.timestamp_s,
        "error_reason", result.error_reason.c_str());
}

PyObject* py_monotonic_now(PyObject*, PyObject*) {
    return PyFloat_FromDouble(
        unitree_gripper::ns_to_seconds(unitree_gripper::monotonic_now_ns()));
}

PyMethodDef module_methods[] = {
    {"query_gear_ratio", py_query_gear_ratio, METH_NOARGS, "Query M4010 gear ratio."},
    {"query_motor_modes", py_query_motor_modes, METH_NOARGS, "Query M4010 motor mode integers."},
    {"acquire_port_lock", py_acquire_port_lock, METH_VARARGS, "Acquire non-blocking flock on serial tty."},
    {"release_port_lock", py_release_port_lock, METH_VARARGS, "Release serial port lock fd."},
    {"probe_motor", reinterpret_cast<PyCFunction>(py_probe_motor), METH_VARARGS | METH_KEYWORDS, "Probe one motor ID with brake/wakeup handshake."},
    {"monotonic_now", py_monotonic_now, METH_NOARGS, "Return steady_clock seconds."},
    {nullptr, nullptr, 0, nullptr},
};

PyModuleDef motor_sdk_module = {
    PyModuleDef_HEAD_INIT,
    "_motor_sdk",
    "Native C++ Unitree Motor SDK serial extension for Dex1-1 gripper",
    -1,
    module_methods,
};

}  // namespace

PyMODINIT_FUNC PyInit__motor_sdk(void) {
    if (PyType_Ready(&PySdkTransportType) < 0) {
        return nullptr;
    }
    if (PyType_Ready(&PyPortWorkerType) < 0) {
        return nullptr;
    }
    PyObject* module = PyModule_Create(&motor_sdk_module);
    if (!module) {
        return nullptr;
    }
    Py_INCREF(&PySdkTransportType);
    if (PyModule_AddObject(module, "SdkTransport", reinterpret_cast<PyObject*>(&PySdkTransportType)) < 0) {
        Py_DECREF(&PySdkTransportType);
        Py_DECREF(module);
        return nullptr;
    }
    Py_INCREF(&PyPortWorkerType);
    if (PyModule_AddObject(module, "PortWorker", reinterpret_cast<PyObject*>(&PyPortWorkerType)) < 0) {
        Py_DECREF(&PyPortWorkerType);
        Py_DECREF(module);
        return nullptr;
    }
    static SdkOutputRouter output_router;
    return module;
}
