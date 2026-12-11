"""The robot's named settings and actions — the same names as the ROS 2 services /rbq/<group>/set_param,
get_param and set_service (docs: SDK › ROS 2 › Services). The C++ SDK has the same client (rbq_sdk::ParamClient).

    ChannelFactoryInitialize(0, "eth0")
    audio = ParamClient("audio")
    audio.Init()
    audio.SetParam({"speaker_volume": 60})
    audio.SetService({"play": "hello.wav"})
    audio.GetParam(["playing", "speaker_volume"])      # {"playing": True, "speaker_volume": 60}

group: "motion", "vision", "camera", "ptz" or "audio". Each call waits for the robot's answer (SetTimeout,
default 3 s). One result per name, in order — one name failing does not stop the others.
"""
import random
import threading
import time
from typing import Any, Callable, Dict, List, NamedTuple, Optional

from cyclonedds.core import Policy
from cyclonedds.qos import Qos
from cyclonedds.util import duration

from ..core.channel import ChannelFactory
from ..idl.rcl_interfaces.msg.dds_ import Parameter_, ParameterValue_
from ..idl.rcl_interfaces.srv.dds_ import (GetParameters_Request_, GetParameters_Response_,
                                           SetParameters_Request_, SetParameters_Response_)

# rcl_interfaces/msg/ParameterType
NOT_SET, BOOL, INTEGER, DOUBLE, STRING = 0, 1, 2, 3, 4


class ParamResult(NamedTuple):
    name: str
    ok: bool
    reason: str  # why it failed, e.g. "unknown parameter", "out of range (0..100)" — empty when ok


def _to_value(v: Any) -> ParameterValue_:
    p = ParameterValue_(type=NOT_SET, bool_value=False, integer_value=0, double_value=0.0, string_value="",
                        byte_array_value=[], bool_array_value=[], integer_array_value=[],
                        double_array_value=[], string_array_value=[])
    if isinstance(v, bool):          # before int: bool is an int in Python
        p.type, p.bool_value = BOOL, v
    elif isinstance(v, int):
        p.type, p.integer_value = INTEGER, v
    elif isinstance(v, float):
        p.type, p.double_value = DOUBLE, v
    elif isinstance(v, str):
        p.type, p.string_value = STRING, v
    else:
        raise TypeError(f"parameter value must be bool, int, float or str, not {type(v).__name__}")
    return p


def _from_value(p: ParameterValue_) -> Any:
    return {BOOL: p.bool_value, INTEGER: p.integer_value, DOUBLE: p.double_value,
            STRING: p.string_value}.get(p.type)  # NOT_SET (unknown name, no value) -> None


class _Service:
    """One ROS 2 service over bare DDS — topics rq<name>Request / rr<name>Reply, the reply matched to its call by
    (client guid, sequence number). Other clients' replies share the topic and are ignored."""

    _QOS = Qos(Policy.Reliability.Reliable(duration(seconds=1)), Policy.History.KeepLast(10))

    def __init__(self, name: str, req_type, res_type):
        factory = ChannelFactory()
        self._guid = random.getrandbits(64)
        self._seq = 0
        self._cond = threading.Condition()
        self._replies: Dict[int, Any] = {}
        self._send = factory.CreateChannel("rq" + name + "Request", req_type)
        self._send.SetWriter(self._QOS)
        self._recv = factory.CreateChannel("rr" + name + "Reply", res_type)
        self._recv.SetReader(self._QOS, self._on_reply)

    def _on_reply(self, res) -> None:
        with self._cond:
            if res.rmw_client_guid != self._guid or res.rmw_sequence_id not in self._replies:
                return  # another client's reply, or one that came after its call timed out
            self._replies[res.rmw_sequence_id] = res
            self._cond.notify_all()

    def call(self, make_request: Callable[[int, int], Any], timeout: float) -> Optional[Any]:
        with self._cond:
            self._seq += 1
            seq = self._seq
            self._replies[seq] = None
        deadline = time.monotonic() + timeout
        # Write waits for the robot's request reader to match, within the timeout
        if not self._send.Write(make_request(self._guid, seq), timeout):
            with self._cond:
                self._replies.pop(seq, None)
            return None
        with self._cond:
            self._cond.wait_for(lambda: self._replies[seq] is not None, max(0.0, deadline - time.monotonic()))
            return self._replies.pop(seq)


class ParamClient:
    def __init__(self, group: str, timeout: float = 3.0):
        self._group = group
        self._timeout = timeout
        self._set_param: Optional[_Service] = None
        self._get_param: Optional[_Service] = None
        self._set_service: Optional[_Service] = None

    def SetTimeout(self, timeout: float) -> None:
        self._timeout = timeout

    def Init(self) -> None:
        base = "/rbq/" + self._group
        self._set_param = _Service(base + "/set_param", SetParameters_Request_, SetParameters_Response_)
        self._get_param = _Service(base + "/get_param", GetParameters_Request_, GetParameters_Response_)
        self._set_service = _Service(base + "/set_service", SetParameters_Request_, SetParameters_Response_)
        time.sleep(0.5)  # let the robot's service find our reply readers, as the RPC clients do (ClientStub.Init)

    def SetParam(self, params: Dict[str, Any]) -> List[ParamResult]:
        """Set values — numbers and text."""
        return self._set(self._set_param, params)

    def SetService(self, params: Dict[str, Any]) -> List[ParamResult]:
        """Run actions and switch features — mostly bool; one-shot actions take True only."""
        return self._set(self._set_service, params)

    def GetParam(self, names: List[str]) -> Dict[str, Any]:
        """Read values. A name the robot does not know, has no value for, or no reply at all gives None."""
        res = self._get_param.call(
            lambda guid, seq: GetParameters_Request_(rmw_client_guid=guid, rmw_sequence_id=seq, names=list(names)),
            self._timeout)
        values = res.values if res is not None else []
        return {n: (_from_value(values[i]) if i < len(values) else None) for i, n in enumerate(names)}

    def _set(self, service: _Service, params: Dict[str, Any]) -> List[ParamResult]:
        entries = [Parameter_(name=n, value=_to_value(v)) for n, v in params.items()]
        res = service.call(
            lambda guid, seq: SetParameters_Request_(rmw_client_guid=guid, rmw_sequence_id=seq, parameters=entries),
            self._timeout)
        out = []
        for i, name in enumerate(params):
            if res is None:
                out.append(ParamResult(name, False, f"no reply - is /rbq/{self._group} running on the robot?"))
            elif i < len(res.results):
                out.append(ParamResult(name, res.results[i].successful, res.results[i].reason))
            else:
                out.append(ParamResult(name, False, "no result"))
        return out
