# HQ：個人專案自動化管理系統

> English summary: HQ is my personal automation system. It runs scheduled health checks and reports on a
> 24-hour Windows host, and manages a task queue with approval, time limits, and a cross-machine lock. The task executor has only run
> on a Mac so far; the Windows version is in development.
> The source repository is private because it contains personal project data; this page describes the design only.

我同時維護好幾個專案，又不能一直守在電腦前，所以設計了 HQ，讓主機定時檢查、產出報告，
只有需要人判斷的事才列進我的待處理清單。任務由 AI 程式代理（Claude Code）執行；流程、規則和驗收條件由我決定，
程式也使用 AI 工具協助撰寫。

原始碼含個人專案資料，因此不公開。本頁只說明設計，截圖為示範資料。

![HQ 儀表板（示範資料）](hq-dashboard-demo.jpg)

## 定時排程

在 24 小時開機的 Windows 主機上，用工作排程器執行：

| 工作 | 時間 | 中斷時的處理 |
|---|---|---|
| 監控儀表板 | 登入後常駐 | 程式異常結束會自動重啟 |
| 健康檢查 | 每日 09:30 | 關機錯過會補跑，有異常才產出報告 |
| 週報 | 每週日 10:00 | 關機錯過會補跑 |

儀表板後端以 Python 標準函式庫撰寫，用背景執行緒定時重新掃描各專案狀態；前端的 3D 畫面使用 three.js。

## 任務佇列

```mermaid
flowchart LR
    A[待辦] -->|人核准，或符合低風險政策| B[就緒]
    B -->|取得租約| C[執行中]
    C -->|驗收通過| D[完成]
    C -->|需要人確認| E[待審查]
    E -->|人確認後| D
    A -->|撤案，須寫理由| F[取消]
```

- **核准後才能執行**：核准時會記錄任務內容的雜湊值，內容改過就必須重新核准
- **時間上限**：每項任務都有時間上限，超過時執行器會終止該項工作
- **可以暫停**：每台電腦都能各自暫停佇列，暫停後不再開始新任務

## 避免重複執行

兩台電腦可能同時看到同一項任務，所以執行前要先取得租約：

- 取得租約才能執行，已被另一台持有就跳過
- 網路中斷或狀態無法確認時，一律不執行
- 租約逾期不會自動接手，因為原本的工作可能還在跑，要由人確認

## 測試

佇列判定器的自我測試目前 110 個案例全數通過，並會把防護換回舊寫法，確認測試真的會失敗。

## 目前進度與限制

- **已在主機上運作**：監控儀表板、每日健康檢查、每週報告
- **只在 Mac 上跑過**：自動執行任務的執行器；之後改由 24 小時主機執行，Mac 版不再作為主力
- **開發中，尚未上線**：執行器的 Windows 版
- **尚未完成的測試**：租約在 Windows 上的連線實測，以及兩台電腦同時搶同一項任務的實機測試
- HQ 管理的是軟體任務，沒有直接控制實體儀器。硬體通訊的經驗在[自走車專案](../README.md)
