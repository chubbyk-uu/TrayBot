"""用 CUDA Graph 重放固定大小批次的前向、反向和梯度裁剪。"""
import torch


class CudaBackward:
    """Capture only deterministic work. Adam and its step counter stay outside.

    Static inputs have a fixed address. A short last minibatch can replace
    parameter.grad in eager mode, so reconnect the captured grad buffers on
    every replay. No optimizer steps or random draws during warm-up.
    """

    def __init__(self, backward, params, inputs):
        self.inputs = tuple(x.clone() for x in inputs)
        self.graph = torch.cuda.CUDAGraph()
        stream = torch.cuda.Stream(device=inputs[0].device)
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                backward(*self.inputs)
        torch.cuda.current_stream().wait_stream(stream)
        with torch.cuda.graph(self.graph, stream=stream):
            self.norm = backward(*self.inputs)
        self.grads = [(p, p.grad) for p in params]

    def replay(self, inputs):
        for dest, src in zip(self.inputs, inputs, strict=True):
            dest.copy_(src)
        for param, grad in self.grads:
            param.grad = grad
        self.graph.replay()
        return self.norm
