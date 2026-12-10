import pytest
from torch import device, nn, tensor
from torch.utils.data import DataLoader, TensorDataset

from tabletop_py.gaze.legacy_outputs import prediction_path
from tabletop_py.gaze.predict import evaluate


def test_legacy_rmse_is_euclidean_and_output_paths_disjoint(tmp_path):
    targets = tensor([[1.0, 1.0, 2.0], [2.0, 3.0, 1.0]])
    x = targets + tensor([3.0, 4.0, 0.0])
    results = evaluate(
        nn.Identity(),
        nn.MSELoss(),
        DataLoader(TensorDataset(x, targets)),
        device("cpu"),
    )
    assert results["rmse"] == pytest.approx(5.0)
    assert list(results["raw_rmse"]) == [3.0, 4.0, 0.0]
    test = prediction_path(tmp_path, "predictions.csv", held_out=True)
    all_rows = prediction_path(tmp_path, "predictions.csv", held_out=False)
    assert test != all_rows and test.name.startswith("held_out_")
    assert all_rows.name.startswith("all_rows_")
