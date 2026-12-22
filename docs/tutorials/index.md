# Tutorials

> 完成 [O-Week](../oweek/) 後，請依序閱讀以下教學。  
> 內容涵蓋實驗室開發慣例、專案結構、機器人連線、ROS 2 跨機通訊、實驗室網路架構與資安。

!!! abstract "學習路徑"

    建議先熟悉 Git 與 Repository 慣例，再學習實機網路與 Middleware 設定。例行檢查時可直接對照[第 8 篇的工作站檢查項目](8.security-check.md#checks)。若已收到資安警告，請先看[事件回報方式](8.security-check.md#report)。

| # | 主題 | 說明 |
|---|------|------|
| 1 | [Commit](1.commit/) | Git commit 格式與撰寫慣例 |
| 2 | [Gitignore](2.gitignore/) | 專案中應忽略哪些檔案 |
| 3 | [Project-based Repository](3.repo/) | 實驗室標準專案目錄結構 |
| 4 | [ETH over SSH](4.eth-over-ssh/) | 乙太網路直連與靜態 IP 設定 |
| 5 | [Zenoh Middleware](5.zenoh-middleware/) | 以 rmw_zenoh 進行跨機 ROS 2 通訊 |
| 6 | [UniFi on NAS](6.unifi-on-nas/) | 在 Synology NAS 以 Container Manager 部署 UniFi Controller |
| 7 | [實驗室網路架構與須知](7.lab-network.md) | WAN／LAN、設備拓樸、網路使用原則與走廊延伸 |
| 8 | [實驗室資安入門](8.security-check.md) | 校方防護重點、工作站常用檢查、疑似挖礦案例、近期攻擊與事件通報 |

!!! tip "與 O-Week 的關係"

    - **§1–§3** 延伸 O-Week Git / Docker 內容，適用於開始 contribute 或建立新專案時。
    - **§4–§5** 面向機器人實驗場景，建議在需要連線至實機或跨機 ROS 2 時再閱讀。
    - **§6** 面向實驗室網路管理，在 Synology NAS 上托管 UniFi Controller 時閱讀。
    - **§7** 適用於接入實驗室網路、排查連線問題或規畫走廊實驗網路時；管理 AP 前也建議先閱讀。
    - **§8** 延伸 O-Week 的 SSH 與 Git 內容，適合所有使用共用工作站、外部專案或雲端服務的成員。
