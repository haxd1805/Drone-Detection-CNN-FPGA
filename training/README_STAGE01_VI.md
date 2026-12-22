# Huong dan checkpoint Training 01 — UAV_CNN_PRIMER25K

Muc tieu: dua bo du lieu Kaggle `archive.zip` va ket qua kiem tra vao project goc,
KHONG sua cac file Gowin RTL, bo trong so cu, hay nhan anh goc.

## Cau truc du kien

```
UAV_CNN_PRIMER25K/
  UAV_CNN_PRIMER25K.gprj       (Gowin project, giu nguyen)
  src/                         (RTL CNN / camera cu, giu nguyen)
  data/uav_v3_s1/              (weights + golden vector cu, giu nguyen)
  impl/                        (ket qua Gowin cu, giu nguyen)
  datasets/
    raw/amateur_uav/           (du lieu goc, se duoc giai nen vao day)
      Database1/Database1/    (JPEG/JPEG + TXT YOLO tu Kaggle)
    audit/amateur_uav/         (manifest, thong ke, anh kiem tra)
    curated/                   (de trong cho den khi QA labels xong)
    generated_96x96/           (de trong cho den khi chot preprocessing)
    splits/                    (chi su dung khi split duoc duyet)
  training/
    scripts/00_verify_project.py
    scripts/01_import_kaggle.py
    scripts/02_make_review_index.py
    scripts/03_make_split_draft.py
    scripts/make_review_sheets.py
    configs/group_assignments_DRAFT.csv
    reports/                   (cac bao cao sinh tu script)
    models/                    (model float tu training moi, CHUA TAO)
    checkpoints/               (ket qua train sau nay, CHUA TAO)
  docs/TRAINING_CHECKPOINTS_VI.md
```

## Cai dat tren Windows / PowerShell

1. Sao luu toan bo thu muc `UAV_CNN_PRIMER25K` hien tai.
2. Giai nen file addon tai thu muc **cha** cua `UAV_CNN_PRIMER25K`.
   Vi du thu muc goc: `C:\FPGA\Projects\UAV_CNN_PRIMER25K`.
   ZIP co san cap `UAV_CNN_PRIMER25K/`, khong giai nen vao ben trong thu muc goc
   neu cong cu giai nen tu dong them mot cap trung ten nua.
3. Kiem tra co `training\scripts\01_import_kaggle.py` o dung thu muc goc.
4. Chep dataset ZIP ban da tai tu Kaggle vao `C:\FPGA\Datasets\archive.zip`
   (hoac dung duong dan hien co cua no).
5. Mo PowerShell **trong thu muc goc** `UAV_CNN_PRIMER25K` va chay:

```powershell
py .\training\scripts\00_verify_project.py
py .\training\scripts\01_import_kaggle.py --archive "C:\FPGA\Datasets\archive.zip"
py .\training\scripts\02_make_review_index.py
py .\training\scripts\03_make_split_draft.py
```

Hay sua lai duong dan ZIP trong lenh dau cho dung may cua ban. Script 01 se giai nen
anh va label vao `datasets\raw\amateur_uav\Database1\Database1\`.
Neu tai ve o Downloads, co the thay tham so bang
`--archive "$env:USERPROFILE\Downloads\archive.zip"`.

Script 02 se tao `training/reports/annotation_review_queue.csv` va
`positive_candidates_NOT_TRAIN_READY.csv`.
Script 03 chi tao `split_proposal_NOT_APPROVED.csv`: KHONG phai train/val/test chinh thuc.

## Xem nhan rong bang contact sheets

Script da co trong `training/scripts/make_review_sheets.py`, can Pillow:

```powershell
py -m pip install pillow
py .\training\scripts\make_review_sheets.py --zip "C:\FPGA\Datasets\archive.zip" --out .\training\reports\empty_label_pages --per-page 24
```

Luon review cac anh nhan rong; vi du 1.JPEG, 15.JPEG, video14_206.JPEG
co UAV nhung nhan rong. Dung gan nhan rong thanh negative tu dong.

## Dieu KHONG lam o checkpoint nay

- Khong ghi de / xoa `.gprj`, `src/`, `data/uav_v3_s1/`, `impl/`.
- Khong sao chep V8.2 vao danh sach source cua Gowin CNN khi chua den buoc tich hop.
- Khong training tu `split_proposal_NOT_APPROVED.csv`.
- Khong resize toan anh thanh 96x96 ngay: UAV rat nho co the bien mat.
- Khong su dung du lieu MNIST trong `ai.zip` cho detector UAV.

## Dieu kien PASS cho checkpoint nay

- Script 01 bao import dataset thanh cong va 4014 image files trong archive.
- Script 02 tao review queue va bao cao ma khong sua nhan.
- Script 03 tao split de xuat va giu `other_or_ambiguous` o HOLD.
- Cac file CNN/Gowin goc con nguyen ven.

Sau do gui `training/reports/review_summary.json` va
`training/reports/split_proposal_summary.json` de tiep tuc QA dataset.
