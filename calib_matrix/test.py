import torch
import torch.nn as nn

if __name__ == '__main__':
    input = torch.randn(1, 256, 28, 28)
    model = nn.PixelShuffle(upscale_factor=2)
    out = torch.cat([model(input), model(input)], dim=1)
    print(model(input).shape)
    print(out.shape)