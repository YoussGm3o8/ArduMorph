import torch

torch.set_num_threads(4)  # small batches: more threads only add overhead
