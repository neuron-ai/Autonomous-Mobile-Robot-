#!/usr/bin/env python3
# encoding: utf-8
"""
clip_embedder.py
-----------------
Wraps a CLIP model so image crops and text queries land in the SAME
vector space. This is what lets vector_memory_node match a typed
phrase like "my keys" against a stored photo crop of actual keys.

Loaded once per process (vector_memory_node instantiates a single
ClipEmbedder at startup) — CLIP init is the expensive part, not
individual embed calls.
"""

import numpy as np
import open_clip
import torch
from PIL import Image


class ClipEmbedder:
    def __init__(self, model_name: str = 'ViT-B-32', pretrained: str = 'laion2b_s34b_b79k',
                 device: str = 'auto'):
        if device == 'auto':
            device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.device = device

        self.model, _, self.preprocess = open_clip.create_model_and_transforms(
            model_name, pretrained=pretrained)
        self.model.to(self.device).eval()
        self.tokenizer = open_clip.get_tokenizer(model_name)
        self.embedding_dim = self.model.visual.output_dim

    @torch.no_grad()
    def embed_image(self, bgr_crop: np.ndarray):
        """bgr_crop: HxWx3 uint8 OpenCV crop. Returns an L2-normalized list[float]."""
        if bgr_crop is None or bgr_crop.size == 0:
            return None
        rgb = bgr_crop[:, :, ::-1]
        tensor = self.preprocess(Image.fromarray(rgb)).unsqueeze(0).to(self.device)
        features = self.model.encode_image(tensor)
        features = features / features.norm(dim=-1, keepdim=True)
        return features[0].cpu().numpy().tolist()

    @torch.no_grad()
    def embed_text(self, text: str):
        """Same space as embed_image — enables text-to-object matching."""
        tokens = self.tokenizer([text]).to(self.device)
        features = self.model.encode_text(tokens)
        features = features / features.norm(dim=-1, keepdim=True)
        return features[0].cpu().numpy().tolist()
