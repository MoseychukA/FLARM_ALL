@echo off
setlocal EnableExtensions DisableDelayedExpansion
chcp 65001 >nul
title GitHub - Send project

set "REPO=%~dp0"
set "IN_REPO="

echo.
echo Отправка изменений проекта в GitHub
echo Папка: %REPO%
echo Проверка большого проекта может занять несколько минут.
echo.

where git >nul 2>&1
if errorlevel 1 (
    echo ОШИБКА: Git не найден. Установите Git for Windows и запустите файл снова.
    goto :failed
)

if not exist "%REPO%\.git\" (
    echo ОШИБКА: В указанной папке не найден репозиторий Git.
    goto :failed
)

pushd "%REPO%" >nul 2>&1
if errorlevel 1 (
    echo ОШИБКА: Не удалось открыть папку проекта.
    goto :failed
)
set "IN_REPO=1"

set "ON_MAIN="
for /f "delims=" %%B in ('git symbolic-ref --quiet HEAD') do (
    if "%%B"=="refs/heads/main" set "ON_MAIN=1"
)
if not defined ON_MAIN (
    echo ОШИБКА: Текущая ветка должна быть main. Отправка остановлена.
    goto :failed
)

for %%S in (MERGE_HEAD CHERRY_PICK_HEAD REVERT_HEAD rebase-merge rebase-apply sequencer) do (
    if exist ".git\%%S" (
        echo ОШИБКА: В Git есть незавершённая операция. Сначала завершите её.
        goto :failed
    )
)

git remote get-url origin >nul 2>&1
if errorlevel 1 (
    echo ОШИБКА: Не настроен адрес GitHub для origin.
    goto :failed
)

echo [1/3] Подготовка всех изменений...
git add -A
if errorlevel 1 (
    echo ОШИБКА: Не удалось подготовить изменения.
    goto :failed
)

git diff --cached --quiet --no-ext-diff --no-renames
if errorlevel 2 (
    echo ОШИБКА: Не удалось проверить подготовленные изменения.
    goto :failed
)
if not errorlevel 1 (
    echo [2/3] Новых изменений нет. Проверяю отправку сохранённых коммитов.
    goto :send
)

echo [2/3] Создание коммита...
git commit -m "Update project files"
if errorlevel 1 (
    echo ОШИБКА: Не удалось создать коммит.
    goto :failed
)

:send
echo [3/3] Отправка в GitHub...
git push origin main
if errorlevel 1 (
    echo ОШИБКА: GitHub не подтвердил отправку. Подробности приведены выше.
    echo Сохранённые локальные коммиты можно отправить повторным запуском.
    goto :failed
)

echo.
echo ГОТОВО: Ветка main отправлена в GitHub.
echo Последний локальный коммит:
git rev-parse --short HEAD
popd
echo.
pause
endlocal
exit /b 0

:failed
echo.
echo Отправка не завершена. Прочитайте сообщение об ошибке выше.
if defined IN_REPO popd
echo.
pause
endlocal
exit /b 1
