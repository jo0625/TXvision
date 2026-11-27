"""Asynchronous parameter services supported by ROS 2 Humble."""
from rcl_interfaces.srv import GetParameters, SetParametersAtomically


class ParameterClient:
    def __init__(self, node, remote):
        self.setter = node.create_client(SetParametersAtomically, f'{remote}/set_parameters_atomically')
        self.getter = node.create_client(GetParameters, f'{remote}/get_parameters')

    def services_are_ready(self):
        return self.setter.service_is_ready() and self.getter.service_is_ready()

    def set_parameters_atomically(self, parameters):
        request = SetParametersAtomically.Request()
        request.parameters = [parameter.to_parameter_msg() for parameter in parameters]
        return self.setter.call_async(request)

    def get_parameters(self, names):
        return self.getter.call_async(GetParameters.Request(names=names))
