"""A small Transformer encoder over the same window the MLP sees.

What it is for
--------------
The MLP sees the whole window at once through dense weights, so it can already
learn any *fixed* weighting over the history. What attention adds is a
weighting that depends on the content: which instants matter can move from one
sample to the next - the last reversal, the moment the rhythm changed. This
model exists to find out whether that matters here, so everything about it
except the architecture is held equal to the MLP: the same lags, the same
future command taps, the same targets, the same standardised loss, the same
splits, the same window sweep, the same seeds and the same scoring.

Tokens
------
Each history lag is one token and, with commands visible, each future command
tap is one more:

    past token at lag j     [dy_j, vy_j, u_j, 0]      (dy at lag 0 is 0 by definition)
    future token at tap k   [0,    0,    u_k, 1]      (the last channel marks the future)
    history-only task       [dy_j, vy_j]

A learned position embedding per token index carries the lag, which is fixed
for a given window. A learned summary token is prepended and its output is
read by a linear head into the same eight standardised targets as the MLP.

Each channel is standardised with one mean and scale pooled over all its
columns, not per column as the MLP does. Per-column scaling would give the dy
at lag 2 and the dy at lag 100 different units, and the attention would then be
comparing tokens whose numbers do not mean the same thing.

Only the pose-blind variant is supported. The pose study found that the arm's
configuration does not change the base's response in this simulation and that
feeding it in makes every network worse at an unseen pose, so there is nothing
for a third architecture to add to that question.

PyTorch is required here and nowhere else; train.py fits this model only when
it can be imported.
"""

import copy
import os

import numpy as np
import torch
from torch import nn

import dataset
import models

torch.set_num_threads(max(1, os.cpu_count() or 1))


class _Network(nn.Module):

    def __init__(self, channels, tokens, outputs, width, heads, layers, feedforward):
        super().__init__()
        self.embed = nn.Linear(channels, width)
        self.summary = nn.Parameter(torch.zeros(1, 1, width))
        self.position = nn.Parameter(torch.zeros(1, tokens + 1, width))
        nn.init.normal_(self.summary, std=0.02)
        nn.init.normal_(self.position, std=0.02)
        layer = nn.TransformerEncoderLayer(width, heads, feedforward, dropout=0.0,
                                           activation="gelu", batch_first=True,
                                           norm_first=True)
        self.encoder = nn.TransformerEncoder(layer, layers,
                                             enable_nested_tensor=False)
        self.norm = nn.LayerNorm(width)
        self.head = nn.Linear(width, outputs)

    def forward(self, tokens):
        hidden = self.embed(tokens)
        hidden = torch.cat((self.summary.expand(len(hidden), -1, -1), hidden), dim=1)
        hidden = self.encoder(hidden + self.position)
        return self.head(self.norm(hidden[:, 0]))


class ChannelScaler:
    """One mean and one scale per physical channel, pooled over its columns."""

    def __init__(self, columns):
        self.mean = {k: float(v.mean()) for k, v in columns.items()}
        self.scale = {k: float(v.std()) if v.std() > 1e-12 else 1.0
                      for k, v in columns.items()}

    def __call__(self, name, values):
        return (values - self.mean[name]) / self.scale[name]

    def state(self):
        return dict(mean=self.mean, scale=self.scale)


class Transformer(models.WindowModel):

    def __init__(self, *args, width=32, heads=4, layers=2, feedforward=64, seed=0,
                 **kwargs):
        super().__init__(*args, **kwargs)
        assert self.arm == "none", (
            "the Transformer is fitted pose-blind only; see the module docstring")
        self.width, self.heads, self.layers = width, heads, layers
        self.feedforward, self.seed = feedforward, seed
        self.name = ("transformer_narx" if self.commands else "transformer_nar")
        self.back = dataset.lags(self.window, self.taps, self.rate)
        self.ahead = (np.array([t for t in dataset.FUTURE_TAPS
                                if t <= max(self.horizons)])
                      if self.commands else np.array([], dtype=int))
        self.network = None
        self.history = []

    # The flat feature row is dataset.features' layout:
    #   dy at back[1:], vy at back, then with commands u at back and u ahead.
    def _columns(self, x):
        n, m = len(self.back), len(self.ahead)
        assert x.shape[1] == (n - 1) + n + ((n + m) if self.commands else 0), (
            "feature row does not have the layout the tokens are cut from")
        columns = dict(dy=x[:, :n - 1], vy=x[:, n - 1:2 * n - 1])
        if self.commands:
            columns["u"] = x[:, 2 * n - 1:3 * n - 1]
            columns["u_next"] = x[:, 3 * n - 1:3 * n - 1 + m]
        return columns

    def _tokens(self, x):
        c = self._columns(x)
        rows, n = len(x), len(self.back)
        zero = np.zeros((rows, 1))
        dy = np.concatenate((zero, self.channels("dy", c["dy"])), axis=1)
        vy = self.channels("vy", c["vy"])
        if not self.commands:
            tokens = np.stack((dy, vy), axis=-1)
        else:
            # Past and future commands are one quantity and share one scale.
            u = self.channels("u", c["u"])
            ahead = self.channels("u", c["u_next"])
            past = np.stack((dy, vy, u, np.zeros((rows, n))), axis=-1)
            m = ahead.shape[1]
            future = np.stack((np.zeros((rows, m)), np.zeros((rows, m)), ahead,
                               np.ones((rows, m))), axis=-1)
            tokens = np.concatenate((past, future), axis=1)
        return torch.from_numpy(np.ascontiguousarray(tokens, dtype=np.float32))

    def _build(self, channels, tokens, outputs):
        torch.manual_seed(self.seed)
        self.shape = (channels, tokens, outputs)
        self.network = _Network(channels, tokens, outputs, self.width, self.heads,
                                self.layers, self.feedforward)

    def _run(self, tokens, batch=4096):
        self.network.eval()
        with torch.no_grad():
            return torch.cat([self.network(tokens[i:i + batch])
                              for i in range(0, len(tokens), batch)]).numpy()

    def fit(self, x, y, validation=None, epochs=120, batch=256, learning_rate=1e-3,
            patience=30, verbose=True):
        # Kept for the record and for the feature count the sweep reports.
        self.x_scaler = dataset.Scaler(x)
        self.y_scaler = dataset.Scaler(y)
        c = self._columns(x)
        pooled = dict(dy=c["dy"], vy=c["vy"])
        if self.commands:
            pooled["u"] = np.concatenate((c["u"], c["u_next"]), axis=1)
        self.channels = ChannelScaler(pooled)

        inputs = self._tokens(x)
        targets = torch.from_numpy(self.y_scaler(y).astype(np.float32))
        if validation is not None:
            val_inputs = self._tokens(validation[0])
            val_targets = self.y_scaler(validation[1])
        self._build(inputs.shape[2], inputs.shape[1], targets.shape[1])
        optimiser = torch.optim.Adam(self.network.parameters(), lr=learning_rate)
        generator = torch.Generator().manual_seed(self.seed + 1)
        best = (np.inf, None, -1)
        self.history = []

        for epoch in range(epochs):
            self.network.train()
            order = torch.randperm(len(inputs), generator=generator)
            total, count = 0.0, 0
            for begin in range(0, len(order), batch):
                rows = order[begin:begin + batch]
                optimiser.zero_grad()
                loss = ((self.network(inputs[rows]) - targets[rows]) ** 2).mean()
                loss.backward()
                nn.utils.clip_grad_norm_(self.network.parameters(), 1.0)
                optimiser.step()
                total += float(loss) * len(rows)
                count += len(rows)
            # The running mean over the epoch's batches, not a separate pass.
            entry = dict(epoch=epoch + 1, train_loss=total / count)
            if validation is not None:
                entry["val_loss"] = float(np.mean(
                    (self._run(val_inputs) - val_targets) ** 2))
                if entry["val_loss"] < best[0]:
                    best = (entry["val_loss"],
                            copy.deepcopy(self.network.state_dict()), epoch + 1)
            self.history.append(entry)
            if verbose and (epoch % 10 == 0 or epoch == epochs - 1):
                print("    epoch %4d  train %.6f%s" % (
                    epoch + 1, entry["train_loss"],
                    "  val %.6f" % entry["val_loss"] if validation is not None else ""))
            if validation is not None and epoch + 1 - best[2] >= patience:
                if verbose:
                    print("    no validation improvement for %d epochs, stopping"
                          % patience)
                break

        self.checkpoint = best[2] if best[1] is not None else len(self.history)
        if best[1] is not None:
            self.network.load_state_dict(best[1])
        return self

    def apply(self, x):
        return self.y_scaler.invert(self._run(self._tokens(x)))

    def predict(self, aligned, index):
        return self.apply(self.features(aligned, index))

    def parameters(self):
        return int(sum(p.numel() for p in self.network.parameters()))

    def settings(self):
        return dict(super().settings(), width=self.width, heads=self.heads,
                    layers=self.layers, feedforward=self.feedforward)

    def state(self):
        return dict(seed=self.seed, parameters=self.parameters(),
                    checkpoint=self.checkpoint,
                    weights={k: v.tolist() for k, v in self.network.state_dict().items()},
                    channels=self.channels.state(),
                    x_scaler=self.x_scaler.state(), y_scaler=self.y_scaler.state(),
                    **self.settings())

    # Pickle the weights as arrays and rebuild the module on load, so that the
    # bundle does not depend on how torch pickles its own objects.
    def __getstate__(self):
        state = dict(self.__dict__)
        network = state.pop("network")
        state["_weights"] = ({k: v.numpy() for k, v in network.state_dict().items()}
                             if network is not None else None)
        return state

    def __setstate__(self, state):
        weights = state.pop("_weights")
        self.__dict__.update(state)
        self.network = None
        if weights is not None:
            self._build(*self.shape)
            self.network.load_state_dict(
                {k: torch.from_numpy(np.array(v)) for k, v in weights.items()})
