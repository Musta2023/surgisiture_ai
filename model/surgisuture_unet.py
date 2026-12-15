"""RGB U-Net for the inner and external wound contours in data_cpu_1000."""

import torch
from torch import Tensor, nn
from torch.nn import functional as F


CLASS_NAMES = ("background", "edge_a_inner", "edge_b_outer")


def double_conv(in_channels: int, out_channels: int) -> nn.Sequential:
    """Two spatially preserving convolutions with per-sample normalization."""
    return nn.Sequential(
        nn.Conv2d(in_channels, out_channels, 3, padding=1, bias=False),
        nn.GroupNorm(8, out_channels),
        nn.ReLU(inplace=True),
        nn.Conv2d(out_channels, out_channels, 3, padding=1, bias=False),
        nn.GroupNorm(8, out_channels),
        nn.ReLU(inplace=True),
    )


class UNet(nn.Module):
    """Map floating-point RGB [N, 3, H, W] in [0, 1] to three logits per pixel.

    H and W must each be at least 16 for four pooling stages. Decoder features
    are resized to the skip tensor's spatial shape, including for odd sizes.
    Module names and widths match train_wound_edges.ipynb checkpoints.
    """

    def __init__(self) -> None:
        super().__init__()
        self.encoders = nn.ModuleList([
            double_conv(3, 16), double_conv(16, 32),
            double_conv(32, 64), double_conv(64, 128),
        ])
        self.center = double_conv(128, 256)
        self.decoders = nn.ModuleList([
            double_conv(256 + 128, 128), double_conv(128 + 64, 64),
            double_conv(64 + 32, 32), double_conv(32 + 16, 16),
        ])
        self.head = nn.Conv2d(16, len(CLASS_NAMES), kernel_size=1)

    def forward(self, x: Tensor) -> Tensor:
        skips = []
        for encoder in self.encoders:
            x = encoder(x)
            skips.append(x)
            x = F.max_pool2d(x, kernel_size=2)

        x = self.center(x)
        for decoder, skip in zip(self.decoders, reversed(skips)):
            x = F.interpolate(x, size=skip.shape[-2:], mode="bilinear", align_corners=False)
            x = decoder(torch.cat((x, skip), dim=1))
        return self.head(x)


