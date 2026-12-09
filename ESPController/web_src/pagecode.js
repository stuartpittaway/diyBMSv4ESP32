// Lightweight replacement for notify.js (unmaintained since 2016, incompatible with jQuery 4)
// Supports the subset of the notify.js API used by this page:
//   $.notify(message, className)
//   $.notify(message, { className, autoHide, autoHideDelay })
// className: 'error' (default), 'success', 'warn' or 'info'
// All notifications stack in the centre of the screen, so they never cover the
// error/warning bars at the top of the page (issue #207).
// Click a notification to dismiss it.
$.notify = function (message, options) {
    if (typeof options === "string") {
        options = { className: options };
    }
    const opts = Object.assign({ className: 'error', autoHide: true, autoHideDelay: 5000 }, options);

    let container = document.getElementById('toasts');
    if (!container) {
        container = document.createElement('div');
        container.id = 'toasts';
        container.className = 'toasts';
        container.setAttribute('aria-live', 'polite');
        document.body.appendChild(container);
    }

    const toast = document.createElement('div');
    toast.className = 'toast toast-' + opts.className;
    toast.setAttribute('role', opts.className === 'error' ? 'alert' : 'status');
    // textContent, never innerHTML - message must not be interpreted as HTML
    toast.textContent = message;
    container.appendChild(toast);

    // Force a reflow so the CSS transition runs (works in background tabs, unlike requestAnimationFrame)
    void toast.offsetWidth;
    toast.classList.add('toast-show');

    let timer = null;
    const hide = function () {
        clearTimeout(timer);
        toast.classList.remove('toast-show');
        setTimeout(function () { toast.remove(); }, 300);
    };
    toast.addEventListener('click', hide);
    if (opts.autoHide) {
        timer = setTimeout(hide, opts.autoHideDelay);
    }
};

// NOTE: echarts.min.js is a custom build containing only the chart types and components
// this page uses (line, bar, grid, tooltip, markLine, visualMap). If you use a new chart
// type or option component (e.g. title, legend, dataZoom, pie), add it to
// tools/echarts_build/entry.js and rebuild - otherwise ECharts silently ignores it.

// Read a design token (CSS custom property) from :root in style.css,
// so the graphs use the same colours/fonts as the active theme. Pass the name without "--".
function themeToken(name) {
    return getComputedStyle(document.documentElement).getPropertyValue('--' + name).trim();
}

// Colour themes (style.css). 'blue' (Blue slate) is the :root default, the others are
// <html data-theme="...">. The choice is saved per browser, not on the controller; the inline
// script in default.htm applies it before the page draws. Keep its list in step with this one.
const THEMES = ['blue', 'teal', 'original', 'daylight'];
const THEME_STORAGE_KEY = 'diybmsTheme';

function currentTheme() {
    const t = document.documentElement.getAttribute('data-theme');
    return THEMES.includes(t) ? t : 'blue';
}

function applyTheme(theme) {
    if (!THEMES.includes(theme)) { theme = 'blue'; }
    if (theme === 'blue') {
        document.documentElement.removeAttribute('data-theme');
    } else {
        document.documentElement.setAttribute('data-theme', theme);
    }
    try {
        if (theme === 'blue') {
            localStorage.removeItem(THEME_STORAGE_KEY);
        } else {
            localStorage.setItem(THEME_STORAGE_KEY, theme);
        }
    } catch (e) {
        // Storage blocked (private window etc.) - theme still applies until the page is reloaded
    }
    rebuildCharts();
}

// ECharts copies the theme colours when a chart is created, so throw the charts away and let
// them be created again with the new colours. g1/g2 (home page) are re-created by updateChart()
// when the home page is showing, g3 (charge current graph) by DrawChargingGraph().
function rebuildCharts() {
    ['g1', 'g2', 'g3'].forEach(function (name) {
        if (window[name]) {
            window[name].dispose();
            window[name] = null;
        }
    });
    disposeBankCharts();
    if (lastMonitorData != null) {
        try {
            updateChart(lastMonitorData);
        } catch (e) {
            console.error("updateChart failed", e);
        }
    }
    if ($('#graph3').is(':visible')) {
        DrawChargingGraph();
    }
}

const INTERNALRULENUMBER = {
    EmergencyStop: 0,
    BMSError: 1,
    CurrentMonitorOverCurrentAmps: 2,
    Individualcellovervoltage: 3,
    Individualcellundervoltage: 4,
    ModuleOverTemperatureInternal: 5,
    ModuleUnderTemperatureInternal: 6,
    IndividualcellovertemperatureExternal: 7,
    IndividualcellundertemperatureExternal: 8,
    CurrentMonitorOverVoltage: 9,
    CurrentMonitorUnderVoltage: 10,
    BankOverVoltage: 11,
    BankUnderVoltage: 12,
    BankRange: 13,
    Timer2: 14,
    Timer1: 15
}
Object.freeze(INTERNALRULENUMBER);

const INTERNALWARNINGCODE = {
    NoWarning: 0,
    ModuleInconsistantBypassVoltage: 1,
    ModuleInconsistantBypassTemperature: 2,
    ModuleInconsistantCodeVersion: 3,
    ModuleInconsistantBoardRevision: 4,
    LoggingEnabledNoSDCard: 5,
    AVRProgrammingMode: 6,
    XSSKEYSync: 7
}
Object.freeze(INTERNALWARNINGCODE);

const INTERNALERRORCODE =
{
    NoError: 0,
    CommunicationsError: 1,
    ModuleCountMismatch: 2,
    TooManyModules: 3,
    WaitingForModulesToReply: 4,
    ZeroVoltModule: 5,
    ControllerMemoryError: 6,
    EmergencyStop: 7
};
Object.freeze(INTERNALERRORCODE);


// TILE_IDS holds an array of the statistic panels on the page
// this array drives the ability to toggle visibility
// DO NOT MODIFY THE ORDER/SEQUENCE - ADD NEW ITEMS AT THE END/USE EMPTY STRINGS
// IF YOU NEED TO DELETE - REPLACE VALUE WITH null
// THEY ARE ARRANGED IN SUB-ARRAY OF 16 ITEMS - CORRESPONDING TO A 16 BIT UNSIGNED VALUE
// PAD ARRAYS TO 16 ITEMS
const TILE_IDS = [
    ["voltage0", "range0", "voltage1", "range1", "voltage2", "range2", "voltage3", "range3", "voltage4", "range4", "voltage5", "range5", "voltage6", "range6", "voltage7", "range7"],
    ["voltage8", "range8", "voltage9", "range9", "voltage10", "range10", "voltage11", "range11", "voltage12", "range12", "voltage13", "range13", "voltage14", "range14", "voltage15", "range15"],
    ["soc", "current", "shuntv", "power", "amphout", "amphin", "damphout", "damphin", "oos", "badcrc", "ignored", "canfail", "sent", "received", "roundtrip", "uptime"],
    ["qlen", "cansent", "canrecd", "dyncvolt", "dynccurr", null, "time100", "time20", "time10", "celltemp", "canrecerr", "chgmode", "nomremainkwh", "lastfull", "maxused", null]
];
Object.freeze(TILE_IDS);

var tileconfig = [];

// Number of cells shown when the home page graph was created
let graphCellCount = 0;

// Home page graph style: 'bar', 'candle' or '3d'. Always starts as 'bar', not saved.
let graphMode = 'bar';
// Show one chart per bank (with bar or candle style) instead of one chart of every cell.
// Remembered in this browser only, the chart style (bar/candle/3D) always starts as bar.
const GRAPH_BANKS_STORAGE_KEY = 'diybmsGraphBanks';
let graphBanks = false;
try {
    graphBanks = localStorage.getItem(GRAPH_BANKS_STORAGE_KEY) === '1';
} catch (e) {
    // Storage blocked (private window etc.) - starts off
}
// The per bank charts, and the number of cells in each
let gBanks = [];
let graphBankCellCount = 0;
// Resizes each per bank chart to match its grid cell, whenever that changes
let bankObserver = null;

// Dispose of the per bank charts and empty the container they live in
function disposeBankCharts() {
    if (bankObserver != null) { bankObserver.disconnect(); }
    gBanks.forEach(function (c) { c.dispose(); });
    gBanks = [];
    $("#graphBanks").empty();
}
// Last /api/monitor2 response, so changing graph style can redraw straight away
let lastMonitorData = null;

// Show the graph element for the current graphMode and highlight its option link
function applyGraphMode() {
    // The 3D view already shows the banks, so the per bank view only applies to bar and candle
    const banksOn = graphBanks && graphMode !== '3d';
    $("#graphOptions a").removeClass("active");
    $("#view" + graphMode).addClass("active");
    $("#viewbanks").prop("checked", graphBanks).prop("disabled", graphMode === '3d');
    // The per bank charts are shown by CSS when this class is set
    $(".graphs").toggleClass("banks", banksOn);
    $("#graph1").toggle(graphMode !== '3d' && !banksOn);
    $("#graph2").toggle(graphMode === '3d');
    $(window).trigger('resize');
}

// Should the home page graph show its bar labels? GRAPH_LABELS (Display Settings):
// 0 = automatic, hidden above 24 cells as they become unreadable (#270), 1 = always, 2 = never (#313)
// Show the friendly name (Display Settings) in a small bubble next to the logo, hidden when blank
function showFriendlyName() {
    const name = (typeof FRIENDLY_NAME === 'string') ? FRIENDLY_NAME : '';
    $("#friendlyNameBadge").text(name).toggle(name.length > 0);
    document.title = name ? name + " - DIY BMS CONTROLLER v4" : "DIY BMS CONTROLLER v4";
}

// count is the number of cells in the chart, it defaults to the chart of every cell
function graphLabelsVisible(count) {
    if (GRAPH_LABELS === 1) { return true; }
    if (GRAPH_LABELS === 2) { return false; }
    return (count === undefined ? graphCellCount : count) <= 24;
}

var timer_postTileVisibiltity = null;

function upload_file() {

    let data = document.getElementById("uploadfile_sel").files[0];
    if (!data) {
        // No file chosen (dialog cancelled)
        return false;
    }
    let xhr = new XMLHttpRequest();
    xhr.open("POST", "/uploadfile", true);
    xhr.setRequestHeader('X-Requested-With', 'XMLHttpRequest');
    xhr.onreadystatechange = function () {
        if (xhr.readyState === XMLHttpRequest.DONE) {
            let status = xhr.status;
            if (status >= 200 && status < 400) {
                //Refresh the storage page
                $("#storage").trigger("click");
                $.notify("File upload success", { autoHide: true, className: 'success' });
            } else {
                $.notify("File upload failed", { autoHide: true, className: 'error' });
            }
        }
    };
    xhr.send(data);
    return false;

}

function CalculateChargeCurrent(value1, value2, highestCellVoltage, maximumchargecurrent, kneemv, cellmaxmv) {
    if (highestCellVoltage < kneemv) {
        // Voltage is below the knee voltage, so use full current
        return maximumchargecurrent;
    }

    let knee_voltage = 0 / 100.0;
    let at_knee = Math.pow(value1, knee_voltage * Math.pow(knee_voltage, value2));

    let target_cell_voltage = (cellmaxmv - kneemv) / 100.0;
    let at_target_cell_voltage = Math.pow(value1, target_cell_voltage * Math.pow(target_cell_voltage, value2));

    let actual_cell_voltage = (highestCellVoltage - kneemv) / 100.0;
    let at_actual_cell_voltage = Math.pow(value1, actual_cell_voltage * Math.pow(actual_cell_voltage, value2));

    let percent = 1 - (at_actual_cell_voltage / at_knee) / at_target_cell_voltage;

    if (percent < 0.01) {
        percent = 0.01;
    }

    return Math.min(maximumchargecurrent, (maximumchargecurrent * percent));
}

function DrawChargingGraph() {
    var xaxisvalues = [];
    var yaxisvalues = [];

    const chargecurrent = parseFloat($("#chargecurrent").val());
    const cellminmv = parseInt($("#cellminmv").val());
    const cellmaxmv = parseInt($("#cellmaxmv").val());
    const kneemv = parseInt($("#kneemv").val());
    const cellmaxspikemv = parseInt($("#cellmaxspikemv").val());

    const value1 = parseFloat($("#cur_val1").val());
    const value2 = parseFloat($("#cur_val2").val());

    for (let voltage = cellminmv; voltage <= cellmaxspikemv; voltage += 5) {
        xaxisvalues.push(voltage);
        yaxisvalues.push(CalculateChargeCurrent(value1, value2, voltage, chargecurrent, kneemv, cellmaxmv));
    }

    if (window.g3 == null) {
        window.g3 = echarts.init(document.getElementById('graph3'))

        let option = {

            tooltip: {
                trigger: 'axis',
                axisPointer: {
                    type: 'cross',
                    label: {
                        backgroundColor: themeToken('chart-tooltip')
                    }
                }
            },
            grid: {
                left: '2%',
                right: '2%',
                bottom: '2%',
                containLabel: true
            },
            xAxis: [
                {
                    type: 'category',
                    boundaryGap: false,
                    data: xaxisvalues,
                    axisLabel: {
                        fontSize: '12',
                        fontFamily: 'monospace',
                        formatter: '{value}mV',
                        color: themeToken('chart-axis-label')
                    }
                }
            ],
            yAxis: [
                {
                    type: 'value',
                    axisLabel: {
                        fontSize: '12',
                        fontFamily: 'monospace',
                        formatter: '{value}A',
                        color: themeToken('chart-axis-label')
                    },
                    splitNumber: 10
                }
            ],
            series: [
                {
                    name: 'Current',
                    type: 'line',
                    areaStyle: {},
                    data: yaxisvalues
                }
            ]
        };

        option && window.g3.setOption(option);
    } else {
        //Update the values
        window.g3.setOption({
            xAxis: { data: xaxisvalues },
            series: { data: yaxisvalues }
        });

    }
}

function switchPage(newPage) {
    if ($("body").hasClass("tilesedit")) {
        // Leaving the Tiles page, hide the tiles which are not selected
        $("body").removeClass("tilesedit");
        $(".info .stat").not(".vistile").hide();
    }
    $(".page").hide();
    $(newPage).show();
    $("#myNav").height("0%");
}

function identifyModule(button, cellid) {
    $.getJSON("/api/identifyModule", { c: cellid }, function (data) { showActionSuccess(); }).fail(function () { $("#iperror").show(); });
}

function restoreconfig(location, filename) {
    let isConfirmed = confirm("Are you sure you wish to restore '" + filename + "' configuration file?");

    if (isConfirmed) {

        alert("Note: Passwords are not restored, you will need to manually change these in the integration page if required.");

        $.ajax({
            type: 'POST',
            url: '/post/restoreconfig',
            data: $.param({ flashram: location, filename: filename }),
            success: function (data) {
                showSuccess();
                alert("Restore complete, you should now reboot the controller.");
            },
            error: function (data) {
                showFailure();
            },
        });

    }
}

// Populate a storage page file list (<ul>) with download links and optional Restore buttons.
// File names are inserted as text (never HTML) and passed to restoreconfig unencoded -
// $.param encodes them exactly once and the controller URL-decodes them.
//   storageType: download "type" parameter ("sdcard" or "flash")
//   location: restoreconfig location (0 = SD card, 1 = flash)
//   isRestorable: function(name) returning true if the file can be restored
function renderFileList(list, files, storageType, location, isRestorable) {
    list.empty();
    if (!files) {
        return;
    }
    $.each(files, function (index, file) {
        if (file == null) {
            return;
        }
        // Each file is {n: name, s: size in bytes}
        const name = file.n;
        let li = $("<li>");
        $("<a>").attr("href", "download?type=" + storageType + "&file=" + encodeURI(name)).text(name).appendTo(li);
        $("<span>").addClass("filesize").text(" " + fileSizeText(file.s)).appendTo(li);
        if (isRestorable(name)) {
            $("<button>").attr("type", "button").addClass("small").text("Restore")
                .on("click", function () { restoreconfig(location, name); })
                .appendTo(li);
        }
        // Files can only be deleted from the SD card
        if (storageType === "sdcard") {
            $("<button>").attr("type", "button").addClass("small").text("Delete")
                .on("click", function () { deletesdfile(name); })
                .appendTo(li);
        }
        list.append(li);
    });
}

function fileSizeText(bytes) {
    if (bytes >= 1048576) { return (bytes / 1048576).toFixed(1) + " MiB"; }
    if (bytes >= 1024) { return (bytes / 1024).toFixed(1) + " KiB"; }
    return bytes + " B";
}

function deletesdfile(filename) {
    if (!confirm("Delete '" + filename + "' from the SD card? This cannot be undone.")) {
        return;
    }

    $.ajax({
        type: 'POST',
        url: '/post/deletefile',
        data: $.param({ filename: filename }),
        success: function (data) {
            showSuccess();
            // Refresh the storage page
            $("#storage").trigger("click");
        },
        error: function (data) {
            showFailure();
        },
    });
}

function refreshCurrentMonitorValues() {
    $.getJSON("/api/currentmonitor",
        function (data) {
            $("#CurrentMonEnabled").prop("checked", data.enabled);
            $("#modbusAddress").val(data.address);
            $("#CurrentMonDev").val(data.devicetype);

            $("#shuntmaxcur").val(data.shuntmaxcur);
            $("#shuntmv").val(data.shuntmv);
            $("#cmvalid").val(data.valid);
            $("#cmtimestampage").val(data.timestampage);

            //INA228 or INA229 based devices
            if (data.devicetype == 0 || data.devicetype == 2) {
                $("#cmbatterycapacity").val(data.batterycapacity);
                $("#cmfullchargevolt").val(data.fullchargevolt.toFixed(2));
                $("#cmtailcurrent").val(data.tailcurrent.toFixed(2));
                $("#cmchargeefficiency").val(data.chargeefficiency.toFixed(1));

                $("#cmtemperature").val(data.temperature);
                $("#cmwatchdog").val(data.watchdog);
                $("#cmresistance").val(data.resistance);
                $("#cmcalibration").val(data.calibration);

                $("#cmtemplimit").val(data.templimit);

                $("#cmundervlimit").val(data.undervlimit);
                $("#cmovervlimit").val(data.overvlimit);

                $("#cmoverclimit").val(data.overclimit);
                $("#cmunderclimit").val(data.underclimit);

                $("#cmoverplimit").val(data.overplimit);
                //Temperature coefficient
                $("#cmtempcoeff").val(data.tempcoeff);

                $("#cmmodel").val(data.model.toString(16));
                $("#cmfirmwarev").val(data.firmwarev.toString(16));

                let d = new Date(data.firmwaredate * 1000);
                $("#cmfirmwaredate").val(d.toString());


                $("#TempCompEnabled").prop("checked", data.TempCompEnabled);
                $("#cmTemperatureOverLimit").val(data.TMPOL);

                $("#cmCurrentOverLimit").val(data.CURROL);
                $("#cmCurrentUnderLimit").val(data.CURRUL);
                $("#cmVoltageOverLimit").val(data.VOLTOL);
                $("#cmVoltageUnderLimit").val(data.VOLTUL);
                $("#cmPowerOverLimit").val(data.POL);

                if (data.RelayState == null) {
                    $("#cmRelayState").val("N/A");
                } else {
                    $("#cmRelayState").val(data.RelayState ? "CLOSED" : "OPEN");
                }

                $("#cmTMPOL").prop("checked", data.T_TMPOL);
                $("#cmCURROL").prop("checked", data.T_CURROL);
                $("#cmCURRUL").prop("checked", data.T_CURRUL);
                $("#cmVOLTOL").prop("checked", data.T_VOLTOL);
                $("#cmVOLTUL").prop("checked", data.T_VOLTUL);
                $("#cmPOL").prop("checked", data.T_POL);
            }

            if (data.enabled) {
                $("#currentmonbasic").show();
                if (data.devicetype == 0 || data.devicetype == 2) {
                    //DIYBMS Current Monitor (internal/external)
                    $("#currentmonadvanced").show();
                    $("#currentmonrelay").show();
                } else {
                    //PZEM-017
                    $("#currentmonadvanced").hide();

                    $("#currentmonrelay").hide();
                }
            } else {
                $("#currentmonadvanced").hide();
                $("#currentmonbasic").hide();
                $("#currentmonrelay").hide();
            }

        }).fail(function () { showRequestFailed(); }
        );

}

// Show and hide tiles based on bit pattern in tileconfig array
function refreshVisibleTiles() {
    for (let i = 0; i < TILE_IDS.length; i++) {
        let tc = TILE_IDS[i];
        let value = tileconfig[i];
        for (let a = tc.length - 1; a >= 0; a--) {
            let visible = (value & 1) == 1 ? true : false;
            value = value >>> 1;
            if (tc[a] != null && tc[a] != undefined && tc[a] != "") {
                let obj = $("#" + tc[a]);
                if (visible) {
                    obj.addClass("vistile");
                    //Only show if we have not force hidden it
                    if (obj.hasClass("hide") == false) {
                        obj.show();
                    }
                } else {
                    obj.hide();
                }
            }
        }
    }
}


//Determine which tiles are visible and store config on controller
//as bitmap pattern
function postTileVisibiltity() {
    $(".stat.vistile.hide").removeClass("vistile");

    let newconfig = [];
    for (let index = 0; index < tileconfig.length; index++) {
        newconfig.push(0);
    }

    for (let i = 0; i < TILE_IDS.length; i++) {
        let tc = TILE_IDS[i];
        let value = 0;
        let v = 0x8000;
        for (let a = 0; a < tc.length; a++) {
            if (tc[a] != null && tc[a] != undefined && tc[a] != "") {
                if ($("#" + tc[a]).hasClass("vistile")) {
                    value = value | v;
                }
            }
            //Right shift onto next item
            v = v >>> 1;
        }
        newconfig[i] = value;
    }

    let diff = false;
    for (let index = 0; index < tileconfig.length; index++) {
        if (tileconfig[index] != newconfig[index]) {
            tileconfig[index] = newconfig[index];
            diff = true;
        }
    }

    if (diff) {
        $.ajax({
            type: 'POST',
            url: '/post/visibletiles',
            //This is crappy, but ESP isn't great at handling POST array values
            data: $.param({ v0: tileconfig[0], v1: tileconfig[1], v2: tileconfig[2], v3: tileconfig[3], v4: tileconfig[4] }),
            success: function (data) {
                //refresh if needed
                if ($('#home').hasClass('active')) {
                    refreshVisibleTiles();
                }
            },
            error: function (data) {
                showFailure();
            },
        });
    }

}


function loadVisibleTileData() {
    //Only refresh if array is empty
    if (tileconfig.length == 0) {

        $.getJSON("/api/tileconfig",
            function (data) {
                for (let i = 0; i < data.tileconfig.values.length; i++) {
                    tileconfig[i] = data.tileconfig.values[i];
                }
                refreshVisibleTiles();
            }).fail(
                function () { showRequestFailed(); }
            );
    }
}


function showFailure() {
    $.notify($("#saveerror").text(), { className: 'error', autoHideDelay: 15000 });
}

function showSuccess() {
    $.notify($("#savesuccess").text(), { className: 'success' });
}
function showActionSuccess() {
    $.notify($("#actionsuccess").text(), { className: 'success' });
}

// Error notification for a failed API request
function showRequestFailed(message) {
    $.notify(message || "Request failed", { autoHide: true, className: 'error' });
}

// Highlight the selected menu item
function setActiveMenu(link) {
    $(".header-right a").removeClass("active");
    $(link).addClass("active");
}

// Allow the given warning numbers to show a notification again
function allowWarningsToReappear(warningNumbers) {
    $.each(warningNumbers, function (index, n) {
        $("#warning" + n).removeData("notify");
    });
}

// Enable/disable a button, dimming it when disabled
function setButtonEnabled(selector, enabled) {
    $(selector).prop('disabled', !enabled).css({ opacity: enabled ? 1.0 : 0.25 });
}


function currentmonitorSubmitForm(form) {
    $.ajax({
        type: $(form).attr('method'),
        url: $(form).attr('action'),
        data: $(form).serialize(),
        success: function (data) {
            $("#currentmonadvanced").hide();
            $("#currentmonbasic").hide();
            $("#currentmonrelay").hide();

            showSuccess();

            //Show spinner for 6 seconds, then refresh page
            $("#loading").show().delay(6000).hide("fast", function () {
                $("#currentmonitor").trigger('click');
            });
        },
        error: function (data) {
            showFailure();
        },
    });
}


function avrProgrammingStatsUpdate(attempts) {
    $.getJSON("/api/avrstatus",
        function (data) {
            if (data.inprogress == 0) {
                //Finished or aborted with error, update display
                $("#avrinfo").empty();
                if (data.result == 0) {
                    $("#avrinfo").html('Success, took ' + data.duration + 'ms, ' + data.size + ' bytes.');
                } else {

                    let errmessage = "";
                    switch (data.result) {
                        case 1:
                            errmessage = "WRONG_DEVICE_ID"
                            break;
                        case 2:
                            errmessage = "COMMIT_FAIL"
                            break;
                        case 3:
                            errmessage = "FAILED_ENTER_PROG_MODE"
                            break;
                        case 4:
                            errmessage = "FAIL_VERIFY"
                            break;
                        case 5:
                            errmessage = "FAIL_PROG_FUSE"
                            break;
                        case 6:
                            errmessage = "INCORRECT_PAGE_CONFIG"
                            break;
                    }

                    $("#avrinfo").html('Failed, error code ' + data.result + ' ' + errmessage);
                }

            } else {
                $("#avrinfo").html("In progress...");

                if (attempts > 0) {
                    attempts--;
                    setTimeout(avrProgrammingStatsUpdate, 1000, attempts);
                }
            }


        }).fail(function () {
            $("#iperror").show();
        });
}

// Calibration calculator: number of voltage readings that are averaged
const CALIB_SAMPLES = 10;
// Give up waiting for readings after this time (long module chains answer late)
const CALIB_TIMEOUT_MS = 30000;

// Status texts of the calibration panel, a language file can override them with calibTexts
function calibText() {
    const en = { start: "Measuring …", done: "New multiplier is in the field. Press 'Save settings' to store it.", fallback: "Timeout – calculated with the readings received.", none: "No reading received." };
    return (typeof calibTexts !== 'undefined') ? calibTexts : en;
}

function calibPanelReset(currentCalib) {
    $('#calibRows tr').removeClass('calnew').find('td:last-child').text('');
    $('#calibCount').text('0 / ' + CALIB_SAMPLES);
    $('#calibAvg, #calibRange, #calibTarget, #calibNew').html('&ndash;');
    $('#calibOld').text((currentCalib !== undefined) ? Number(currentCalib).toFixed(5) : '–');
    $('#Calib').removeClass('calchanged');
}

function configureModule(button, cellid, attempts, refresh) {
    $('#loading').show();
    // Clicking "Configure" (refresh not given) always reads the settings fresh from the module,
    // retries only wait for that read to complete
    if (refresh === undefined) { refresh = true; }

    //Select correct row in table
    $(button).parent().parent().parent().find(".selected").removeClass("selected");
    $(button).parent().parent().addClass("selected");

    const query = refresh ? { c: cellid, r: 1 } : { c: cellid };
    $.getJSON("/api/modules", query,
        function (data) {
            $('#c').val(data.settings.id);
            $('#m').val(data.settings.id);

            // Wait until the settings are fresh and a voltage reading arrived after them,
            // this reading is the base for the calibration calculator
            if (data.settings.Ready == true) {
                const currentReading = data.settings.mV / 1000.0;
                $("#ActualVoltage").val(currentReading.toFixed(3));

                $("#settingConfig h2").html("Settings for module bank:" + data.settings.bank + " module:" + data.settings.module);

                //Populate settings div
                $('#ModuleId').val(data.settings.id);
                $('#Version').html(data.settings.ver.toString() + ' / <a href="https://github.com/stuartpittaway/diyBMSv4ESP32/commit/' + data.settings.code.toString(16) + '" rel="noreferrer" target="_blank">' + data.settings.code.toString(16) + '</a>');
                $('#BypassOverTempShutdown').val(data.settings.BypassOverTempShutdown);
                $('#BypassThresholdmV').val(data.settings.BypassThresholdmV);
                $('#Calib').val(data.settings.Calib.toFixed(5));
                calibPanelReset(data.settings.Calib);
                // Remember the multiplier stored in the module and the reading taken with it,
                // so pressing "Calculate" again does not compound the correction
                $('#CalculateCalibration').data('baseCalib', data.settings.Calib).data('baseReading', currentReading);
                $('#ExtBCoef').val(data.settings.ExtBCoef);
                $('#IntBCoef').val(data.settings.IntBCoef);
                $('#LoadRes').val(data.settings.LoadRes.toFixed(2));
                $('#mVPerADC').val(data.settings.mVPerADC.toFixed(2));

                // Some modules (e.g. v490 all-in-one) prohibit configuration changes
                $('#ActualVoltage, #Calib, #BypassThresholdmV, #BypassOverTempShutdown').prop('disabled', !!data.settings.Prohibited);
                $('#CalculateCalibration').toggle(!data.settings.Prohibited);

                if (data.settings.ver === 490) {
                    $('#ParasiteVoltage').val(data.settings.Parasite);
                    $('#FanSwitchOnT').val(data.settings.FanSwitchOnT);
                    $('#RelayMinV').val(data.settings.RelayMinV);
                    $('#RelayRange').val(data.settings.RelayRange);

                    $('#RunAwayMinmV').val(data.settings.RunAwayMinmV);
                    $('#RunAwayDiffmV').val(data.settings.RunAwayDiffmV);

                    $('#v490_1, #v490_2, #v490_3, #v490_4, #v490_5, #v490_6').show();

                    $('#FanSwitchOnT, #RelayMinV, #RelayRange, #RunAwayMinmV, #RunAwayDiffmV').prop('disabled', !!data.settings.Prohibited);

                } else {
                    $('#v490_1, #v490_2, #v490_3, #v490_4, #v490_5, #v490_6').hide();
                }

                $("#settingConfig").show();
                $('#loading').hide();
            } else {
                //Data not ready yet, we will have to try again soon
                $('#settingConfig').hide();

                if (attempts > 0) {
                    //Call back to refresh page, only try for a limited number of attempts
                    attempts--;
                    setTimeout(configureModule, 1500, button, cellid, attempts, false);
                }
            }
        }).fail(function () {
            $("#iperror").show();
        });
}

function secondsToHms(seconds) {

    seconds = Number(seconds);

    if (seconds < 0) {
        return "";
    }

    let d = Math.floor(seconds / (3600 * 24));
    let h = Math.floor(seconds % (3600 * 24) / 3600);
    let m = Math.floor(seconds % 3600 / 60);
    let s = Math.floor(seconds % 60);

    let dDisplay = d > 0 ? d + "d" : "";
    let hDisplay = h > 0 ? h + "h" : "";
    let mDisplay = m > 0 ? m + "m" : "";
    let sDisplay = h > 0 ? "" : (s > 0 ? s + "s" : "");
    return dDisplay + hDisplay + mDisplay + sDisplay;
}

// Build the ECharts option for a chart with the cell voltages above and the temperatures below.
// Used for the single chart of every cell and for each chart of the per bank view.
//   markLineData: lines drawn across the voltage bars
//   cellCount:    number of cells in this chart, bar labels are hidden when there are too many
//   compact:      smaller layout for the per bank charts: pixel sized grids, small fonts and markers,
//                 and no labels on the min/max/bypass markers (the tooltip has those values)
function buildCellChartOption(markLineData, cellCount, compact) {
    const option = {
        tooltip: {
            show: true, axisPointer: {
                type: 'cross', label: {
                    backgroundColor: themeToken('chart-tooltip')
                }
            }
        },
        legend: {
            show: false
        },
        xAxis: [{
            gridIndex: 0, type: 'category', axisLine: {
                lineStyle: {
                    color: themeToken('chart-axis')
                }
            }
        }, {
            gridIndex: 1, type: 'category', axisLine: {
                lineStyle: { color: themeToken('chart-axis') }
            }
        }],
        yAxis: [{
            id: 0, gridIndex: 0, name: 'Volts', type: 'value', min: 2.5, max: 4.5, interval: 0.25, position: 'left',
            axisLine: {
                lineStyle: {
                    color: themeToken('chart-axis')
                }
            },
            axisLabel: {
                formatter: function (value, index) {
                    return value.toFixed(2);
                }
            }
        },
        {
            id: 1,
            gridIndex: 0, name: 'Bypass', type: 'value', min: 0,
            max: 100, interval: 10, position: 'right',
            axisLabel: { formatter: '{value}%' },
            splitLine: { show: false },
            axisLine: { lineStyle: { type: 'dotted', color: themeToken('chart-axis') } },
            axisTick: { show: false }
        },
        {
            id: 2,
            gridIndex: 1,
            name: 'Temperature',
            type: 'value',
            interval: 10,
            position: 'left',
            axisLine: {
                lineStyle: { color: themeToken('chart-axis') }
            },
            axisLabel: { formatter: '{value}°C' }
        }],
        series: [
            {
                xAxisIndex: 0,
                name: 'Voltage',
                yAxisIndex: 0,
                type: 'bar',
                data: [],
                markLine: {
                    silent: true, symbol: 'none', data: markLineData
                },
                itemStyle: { color: themeToken('chart-bar'), borderRadius: [8, 8, 0, 0] },
                label: {
                    show: true, position: 'insideBottom', distance: 10, align: 'left', verticalAlign: 'middle', rotate: 90, formatter: '{c}V', fontSize: 24, color: themeToken('chart-label'), fontFamily: themeToken('font-mono')
                }
            }, {
                // Candle view: body spans the cell's min to max voltage
                xAxisIndex: 0,
                name: 'Range',
                yAxisIndex: 0,
                type: 'candlestick',
                data: [],
                barMaxWidth: 40,
                itemStyle: { borderWidth: 1 },
                tooltip: {
                    formatter: function (p) {
                        // ECharts puts the category index in front of the [open, close, lowest, highest] values
                        // of a candlestick item, so read from the end of the array
                        const val = p.data.value;
                        return p.name + '<br/>Min: ' + val[val.length - 4].toFixed(3) + 'V<br/>Max: ' + val[val.length - 3].toFixed(3) + 'V';
                    }
                }
            }, {
                // Candle view: zero height candle, drawn as a horizontal line at the current voltage
                xAxisIndex: 0,
                name: 'Current',
                yAxisIndex: 0,
                type: 'candlestick',
                data: [],
                barMaxWidth: 40,
                markLine: { silent: true, symbol: 'none', data: [] },
                tooltip: {
                    formatter: function (p) {
                        // Index comes first, see the Range tooltip above
                        const val = p.data.value;
                        return p.name + '<br/>' + val[val.length - 4].toFixed(3) + 'V';
                    }
                }
            }, {
                xAxisIndex: 0,
                name: 'Min V',
                yAxisIndex: 0,
                type: 'line',
                data: [],
                label: {
                    show: true, position: 'bottom', distance: 5, formatter: '{c}V', fontSize: 14, color: themeToken('chart-label'), fontFamily: themeToken('font-mono')
                },
                symbolSize: 16,
                symbol: ['circle'],
                itemStyle: { color: themeToken('chart-minmax') },
                // Only show the symbols, not the line between them
                lineStyle: { color: 'transparent' }
            }, {
                xAxisIndex: 0,
                name: 'Max V',
                yAxisIndex: 0,
                type: 'line',
                data: [],
                label: {
                    show: true, position: 'top', distance: 5, formatter: '{c}V', fontSize: 14, color: themeToken('chart-minmax'), fontFamily: themeToken('font-mono')
                },
                symbolSize: 16,
                symbol: ['arrow'],
                itemStyle: { color: themeToken('chart-minmax') },
                lineStyle: { color: 'transparent' }
            }, {
                xAxisIndex: 0,
                name: 'Bypass',
                yAxisIndex: 1,
                type: 'line',
                data: [],
                label: {
                    show: true, position: 'right', distance: 5, formatter: '{c}%', fontSize: 14, color: themeToken('chart-pwm'), fontFamily: themeToken('font-mono')
                },
                symbolSize: 16,
                symbol: ['square'],
                itemStyle: { color: themeToken('chart-pwm') },
                lineStyle: { color: 'transparent' }
            }, {
                xAxisIndex: 1,
                yAxisIndex: 2,
                name: 'BypassTemperature',
                type: 'bar',
                data: [],
                itemStyle: { color: themeToken('chart-bar'), borderRadius: [8, 8, 0, 0] },
                label: {
                    show: true, position: 'insideBottom', distance: 8,
                    align: 'left', verticalAlign: 'middle',
                    rotate: 90, formatter: '{c}°C', fontSize: 20, color: themeToken('chart-label'), fontFamily: themeToken('font-mono')
                }
            }, {
                xAxisIndex: 1,
                yAxisIndex: 2,
                name: 'CellTemperature',
                type: 'bar',
                data: [],
                itemStyle: { color: themeToken('chart-bar'), borderRadius: [8, 8, 0, 0] },
                label: {
                    show: true, position: 'insideBottom', distance: 8,
                    align: 'left', verticalAlign: 'middle', rotate: 90,
                    formatter: '{c}°C', fontSize: 20, color: themeToken('chart-label'), fontFamily: themeToken('font-mono')
                }
            }
        ],
        grid: [
            {
                containLabel: false, left: '4%', right: '4%', bottom: '30%'

            }, {
                containLabel: false, left: '4%', right: '4%', top: '76%'
            }]
    };

    const showLabels = graphLabelsVisible(cellCount);
    for (const element of option.series) {
        if (element.label) { element.label.show = showLabels; }
    }

    if (compact) {
        // Pixel sizes, the per bank charts have a fixed height: voltages on top, temperatures below
        option.grid = [
            { containLabel: false, left: 46, right: 50, top: 24, bottom: 140 },
            { containLabel: false, left: 46, right: 50, top: 232, bottom: 26 }];
        // The temperature axis labels already show the unit, the name clips the first cell label
        option.yAxis[2].name = '';
        for (const element of option.series) {
            if (element.symbolSize) { element.symbolSize = 9; }
            if (element.label) {
                if (element.label.rotate === 90) {
                    // Values inside the voltage and temperature bars
                    element.label.fontSize = 12;
                    element.label.distance = 6;
                } else {
                    element.label.show = false;
                }
            }
        }
    }

    return option;
}

function updateChart(jsondata) {
        
      let labels = [];
    let cells = [];
    let bank = [];
    let voltages = [];
    let voltagesmin = [];
    let voltagesmax = [];
    let tempint = [];
    let tempext = [];
    let pwm = [];

    let minVoltage = DEFAULT_GRAPH_MIN_VOLTAGE / 1000.0;
    let maxVoltage = DEFAULT_GRAPH_MAX_VOLTAGE / 1000.0;

    let minExtTemp = 999;
    let maxExtTemp = -999;

    var bankNumber = 0;
    let cellsInBank = 0;

    // Banks alternate between two colours (--chart-bank-1 and --chart-bank-4 theme tokens),
    // so neighbouring banks can be told apart: bank 0 = first, bank 1 = second, bank 2 = first...
    const bankPalette = [themeToken('chart-bank-1'), themeToken('chart-bank-4')];
    // The per bank view has a heading on each chart, so there all the bars share one colour
    const banksOn = graphBanks && graphMode !== '3d';
    const colours = [];
    for (let i = 0; i < 16; i++) { colours.push(banksOn ? themeToken('chart-bar') : bankPalette[i % bankPalette.length]); }

    const red = themeToken('chart-bypass')

    const highestCell = themeToken('chart-highest')
    const lowestCell = themeToken('chart-lowest')
    const labelColour = themeToken('chart-label')

    let markLineData = [];

    markLineData.push({ name: 'avg', type: 'average', lineStyle: { color: labelColour, width: 3, type: 'dotted', opacity: 0.4 }, label: { distance: [10, 0], position: 'start', color: labelColour, textBorderColor: themeToken('chart-label-outline'), textBorderWidth: 2 } });

    let xAxis = 0;
    for (let index = 0; index < jsondata.banks; index++) {
        markLineData.push({ name: "Bank " + index, xAxis: xAxis, lineStyle: { color: colours[index], width: 4, type: 'dashed', opacity: 0.5 }, label: { show: true, distance: [0, 0], formatter: '{b}', color: labelColour, textBorderColor: colours[index], textBorderWidth: 2 } });
        xAxis += jsondata.seriesmodules;
    }

    if (jsondata.voltages) {
        //Clone array of voltages
        let tempArray = jsondata.voltages.slice();

        //Split voltages into banks (numeric sort - default sort() compares as strings)
        let sorted_voltages = [];
        for (let i = 0; i < jsondata.banks; i++) {
            let unsorted = tempArray.splice(0, jsondata.seriesmodules);
            sorted_voltages.push(unsorted.sort((a, b) => a - b));
        }

        for (let i = 0; i < jsondata.voltages.length; i++) {
            labels.push(bankNumber + "/" + i);

            // Make different banks different colours (stripes)
            let stdcolor = colours[bankNumber];

            let color = stdcolor;

            //Highlight lowest cell voltage in this bank
            if (jsondata.voltages[i] === sorted_voltages[bankNumber][0]) {
                color = lowestCell;
            }
            //Highlight highest cell voltage in this bank
            if (jsondata.voltages[i] === sorted_voltages[bankNumber][jsondata.seriesmodules - 1]) {
                color = highestCell;
            }
            // Red
            if (jsondata.bypass[i] === 1) {
                color = red;
            }

            const v = (parseFloat(jsondata.voltages[i]) / 1000.0);
            voltages.push({ value: v, itemStyle: { color: color } });

            //Auto scale graph is outside of normal bounds
            if (v > maxVoltage) { maxVoltage = v; }
            if (v < minVoltage) { minVoltage = v; }

            if (jsondata.minvoltages) {
                voltagesmin.push((parseFloat(jsondata.minvoltages[i]) / 1000.0));
            }
            if (jsondata.maxvoltages) {
                voltagesmax.push((parseFloat(jsondata.maxvoltages[i]) / 1000.0));
            }

            bank.push(bankNumber);
            cells.push(i);


            cellsInBank++;
            if (cellsInBank == jsondata.seriesmodules) {
                cellsInBank = 0;
                bankNumber++;
            }

            color = jsondata.bypasshot[i] == 1 ? red : stdcolor;
            tempint.push({ value: jsondata.inttemp[i], itemStyle: { color: color } });
            let exttemp = (jsondata.exttemp[i] == -40 ? 0 : jsondata.exttemp[i]);
            tempext.push({ value: exttemp, itemStyle: { color: stdcolor } });

            if (jsondata.exttemp[i] != null) {
                if (exttemp > maxExtTemp) {
                    maxExtTemp = exttemp;
                }
                if (exttemp < minExtTemp) {
                    minExtTemp = exttemp;
                }
            }


            pwm.push({ value: jsondata.bypasspwm[i] == 0 ? null : Math.trunc(jsondata.bypasspwm[i] / 255 * 100) });
        }
    }

    //Scale down for low voltages
    if (minVoltage < 0) { minVoltage = 0; }

    if (jsondata) {
        $("#badcrc .v").html(jsondata.badcrc);
        $("#ignored .v").html(jsondata.ignored);
        $("#sent .v").html(jsondata.sent);
        $("#received .v").html(jsondata.received);
        $("#roundtrip .v").html(jsondata.roundtrip);
        $("#oos .v").html(jsondata.oos);
        $("#canfail .v").html(jsondata.can_fail);
        $("#canrecerr .v").html(jsondata.can_r_err);
        $("#cansent .v").html(jsondata.can_sent);
        $("#canrecd .v").html(jsondata.can_rec);
        $("#qlen .v").html(jsondata.qlen);
        $("#uptime .v").html(secondsToHms(jsondata.uptime));
        if (minExtTemp == 999 || maxExtTemp == -999) {
            $("#celltemp .v").html("");
        } else {
            $("#celltemp .v").html(minExtTemp + "/" + maxExtTemp + "&deg;C");
        }

        if (jsondata.activerules == 0) {
            $("#activerules").hide();
        } else {
            $("#activerules").html(jsondata.activerules);
            $("#activerules").show(400);
        }

        if (jsondata.dyncv) {
            $("#dyncvolt .v").html(parseFloat(jsondata.dyncv / 10).toFixed(2) + "V");
        } else { $("#dyncvolt .v").html(""); }

        if (jsondata.dyncc) {
            $("#dynccurr .v").html(parseFloat(jsondata.dyncc / 10).toFixed(2) + "A");
        } else { $("#dynccurr .v").html(""); }



        switch (jsondata.cmode) {
            case 0: $("#chgmode .v").html("Standard"); break;
            case 1: $("#chgmode .v").html("Absorb " + secondsToHms(jsondata.ctime)); break;
            case 2: $("#chgmode .v").html("Float " + secondsToHms(jsondata.ctime)); break;
            case 3: $("#chgmode .v").html("Dynamic"); break;
            case 4: $("#chgmode .v").html("Stopped"); break;
            default: $("#chgmode .v").html("Unknown");
        }
    }

    if (jsondata.bankv) {
        for (let bankNumber = 0; bankNumber < jsondata.bankv.length; bankNumber++) {
            $("#voltage" + bankNumber + " .v").html((parseFloat(jsondata.bankv[bankNumber]) / 1000.0).toFixed(2) + "V");
            $("#range" + bankNumber + " .v").html(jsondata.voltrange[bankNumber] + "mV");
            $("#voltage" + bankNumber).removeClass("hide");
            $("#range" + bankNumber).removeClass("hide");
        }

        for (let bankNumber = jsondata.bankv.length; bankNumber < MAXIMUM_NUMBER_OF_BANKS; bankNumber++) {
            $("#voltage" + bankNumber).hide().addClass("hide");
            $("#range" + bankNumber).hide().addClass("hide");
        }
    }


    if (jsondata.current) {
        if (jsondata.current[0] == null) {
            $("#current .v").html("");
            $("#current").removeClass("charging discharging");
            $("#shuntv .v").html("");
            $("#soc .v").html("");
            $("#nomremainkwh .v").html("");
            document.getElementById("soc").style.removeProperty("--soc");
            $("#power .v").html("");
            $("#amphout .v").html("");
            $("#amphin .v").html("");
            $("#damphout .v").html("");
            $("#damphin .v").html("");
            $("#time100 .v").html("");
            $("#time10 .v").html("");
            $("#time20 .v").html("");
            $("#lastfull .v").html("");
            $("#maxused .v").html("");
        } else {
            var data = jsondata.current[0];
            const amps = parseFloat(data.c);
            const soc = parseFloat(data.soc);
            $("#current .v").html(amps.toFixed(2) + "A");
            // Negative current is discharging (see defines.h)
            $("#current").toggleClass("charging", amps > 0).toggleClass("discharging", amps < 0);
            $("#shuntv .v").html(parseFloat(data.v).toFixed(2) + "V");
            $("#soc .v").html(soc.toFixed(2) + "%");
            $("#nomremainkwh .v").html(parseFloat(data.nomremainkwh).toFixed(2) + "kWh");
            // Drives the fill bar behind the S.o.C tile (style.css)
            document.getElementById("soc").style.setProperty("--soc", Math.max(0, Math.min(100, soc)) + "%");
            $("#power .v").html(parseFloat(data.p) + "W");
            $("#amphout .v").html((parseFloat(data.mahout) / 1000).toFixed(3));
            $("#amphin .v").html((parseFloat(data.mahin) / 1000).toFixed(3));
            $("#damphout .v").html((parseFloat(data.dmahout) / 1000).toFixed(3));
            $("#damphin .v").html((parseFloat(data.dmahin) / 1000).toFixed(3));

            if (data.time100 > 0) {
                $("#time100 .v").html(secondsToHms(data.time100));
            } else { $("#time100 .v").html("&infin;"); }
            if (data.time20 > 0) {
                $("#time20 .v").html(secondsToHms(data.time20));
            } else { $("#time20 .v").html("&infin;"); }
            if (data.time10 > 0) {
                $("#time10 .v").html(secondsToHms(data.time10));
            } else { $("#time10 .v").html("&infin;"); }

            // Only sent by the onboard current monitor, once it has seen a full charge.
            // lastfull is 0 when the controller clock was not set at the time.
            if (data.lastfull === undefined) {
                $("#lastfull .v").html("");
                $("#maxused .v").html("");
            } else {
                $("#lastfull .v").text(data.lastfull > 0 ? new Date(data.lastfull * 1000).toLocaleString() : "unknown");
                $("#maxused .v").text((data.maxusedmah / 1000).toFixed(1) + "Ah");
            }
        }
    }

    //Loop size needs increasing when more warnings are added
    if (jsondata.warnings) {
        for (let warning = 1; warning <= 9; warning++) {
            if (jsondata.warnings.includes(warning)) {
                //Once a warning has triggered, hide it from showing in the future
                if ($("#warning" + warning).data("notify") == undefined) {
                    $("#warning" + warning).data("notify", 1);
                    $.notify($("#warning" + warning).text(), { autoHideDelay: 15000, className: 'warn' });
                }
            }
        }

        //Allow charge/discharge warnings to reappear
        if (jsondata.warnings.includes(7) == false) {
            $("#warning7").removeData("notify");
        }
        if (jsondata.warnings.includes(8) == false) {
            $("#warning8").removeData("notify");
        }
    }

    //Needs increasing when more errors are added
    if (jsondata.errors) {
        for (let error = 1; error <= 7; error++) {
            if (jsondata.errors.includes(error)) {
                $("#error" + error).show();

                if (error == INTERNALERRORCODE.ModuleCountMismatch) {
                    $("#missingmodule1").html(jsondata.modulesfnd);
                    $("#missingmodule2").html(jsondata.banks * jsondata.seriesmodules);
                }
            } else {
                $("#error" + error).hide();
            }
        }
    }

    $("#info").show();
    $("#iperror").hide();

    if ($('#modulesPage').is(':visible')) {
        //The modules page is visible
        var tbody = $("#modulesRows");

        if ($('#modulesRows tr').length != cells.length) {
            $("#settingConfig").hide();

            //Add rows if they dont exist (or incorrect amount)
            $(tbody).find("tr").remove();

            $.each(cells, function (index, value) {
                $(tbody).append("<tr><td>"
                    + bank[index]
                    + "</td><td>" + value + "</td><td></td><td class='hide'></td><td class='hide'></td>"
                    + "<td class='hide'></td><td class='hide'></td><td class='hide'></td><td class='hide'></td><td class='hide'></td><td class='hide'></td>"
                    + "<td><button type='button' onclick='return identifyModule(this," + index + ");'>Identify</button>"
                    + "<button type='button' onclick='return configureModule(this," + index + ",20);'>Configure</button></td></tr>")
            });
        }

        var rows = $(tbody).find("tr");

        $.each(cells, function (index, value) {
            var columns = $(rows[index]).find("td");
            $(columns[2]).html(voltages[index].value.toFixed(3));
            if (voltagesmin.length > 0) {
                $(columns[3]).html(voltagesmin[index].toFixed(3));
            } else {
                $(columns[3]).html("n/a");
            }
            if (voltagesmax.length > 0) {
                $(columns[4]).html(voltagesmax[index].toFixed(3));
            } else {
                $(columns[4]).html("n/a");
            }
            $(columns[5]).html(tempint[index].value);
            $(columns[6]).html(tempext[index].value);
            $(columns[7]).html(pwm[index].value);
        });

        //As the module page is open, we refresh the last 3 columns using seperate JSON web service to keep the monitor2
        //packets as small as possible

        $.getJSON("/api/monitor3", function (jsondata) {
            var tbody = $("#modulesRows");
            var rows = $(tbody).find("tr");
            $.each(cells, function (index, value) {
                var columns = $(rows[index]).find("td");
                $(columns[8]).html(jsondata.badpacket[index]);
                $(columns[9]).html(jsondata.pktrecvd[index]);
                $(columns[10]).html(jsondata.balcurrent[index]);
            });
        });
    }


    if ($('#homePage').is(':visible')) {
        if (window.g1 == null && $('#graph1').css('display') != 'none') {
            // based on prepared DOM, initialize echarts instance
            window.g1 = echarts.init(document.getElementById('graph1'))

            // Chart for every cell (the per bank charts are created further down)
            graphCellCount = jsondata.voltages ? jsondata.voltages.length : 0;
            g1.setOption(buildCellChartOption(markLineData, graphCellCount));

        }

        if (window.g2 == null && $('#graph2').css('display') != 'none' && window.Graph3DAvailable === true) {
            window.g2 = echarts.init(document.getElementById('graph2'));

            var Option3dBar = {
                tooltip: {},
                visualMap: { max: 4, inRange: { color: ['#313695', '#4575b4', '#74add1', '#abd9e9', '#e0f3f8', '#ffffbf', '#fee090', '#fdae61', '#f46d43', '#d73027', '#a50026'] } },
                xAxis3D: { type: 'category', data: [], name: 'Cell', nameTextStyle: { color: themeToken('chart-axis-label') } },
                yAxis3D: { type: 'category', data: [], name: 'Bank', nameTextStyle: { color: themeToken('chart-axis-label') } },
                zAxis3D: { type: 'value', name: 'Voltage', nameTextStyle: { color: themeToken('chart-axis-label') } },
                grid3D: {
                    boxWidth: 200,
                    boxDepth: 80,
                    viewControl: {
                        // projection: 'orthographic'
                    },
                    light: {
                        main: {
                            intensity: 1.2,
                            shadow: true
                        },
                        ambient: {
                            intensity: 0.3
                        }
                    }
                },
                series: [{
                    type: 'bar3D',
                    data: [],
                    shading: 'lambert',
                    label: { textStyle: { fontSize: 16, borderWidth: 1, color: themeToken('chart-axis-label') } },

                    emphasis: {
                        label: {
                            textStyle: {
                                fontSize: 16,
                                color: themeToken('chart-emphasis-label')
                            }
                        },
                        itemStyle: { color: themeToken('chart-emphasis') }
                    }
                }]
            };

            g2.setOption(Option3dBar);
        }


        // Candle view draws each cell from its minimum to maximum, so include those in the voltage
        // scale.  The scale is worked out once so every chart (including each bank) uses the same one.
        const candle = (graphMode === 'candle');
        if (candle) {
            for (let i = 0; i < voltages.length; i++) {
                if (Number.isFinite(voltagesmax[i]) && voltagesmax[i] > maxVoltage) { maxVoltage = voltagesmax[i]; }
                if (Number.isFinite(voltagesmin[i]) && voltagesmin[i] < minVoltage) { minVoltage = voltagesmin[i]; }
            }
        }

        // Temperature scale shared by the per bank charts: whole tens of degrees, at least 0 to 30
        let tempMin = 0;
        let tempMax = 30;
        for (const t of tempint.concat(tempext)) {
            if (Number.isFinite(t.value)) {
                tempMin = Math.min(tempMin, Math.floor(t.value / 10) * 10);
                tempMax = Math.max(tempMax, Math.ceil(t.value / 10) * 10);
            }
        }

        // Put the cells from (inclusive) to (exclusive) into a chart.
        // Min V / Max V keep their labels in candle view, but hide their symbols as the candle shows them
        const fillCellChart = function (chart, from, to, markLines, compact) {
            const minMaxSymbol = candle ? 0 : (compact ? 9 : 16);
            let candleRange = [];
            let candleCurrent = [];
            let candleMarkLine = [];

            if (candle) {
                let total = 0;
                for (let i = from; i < to; i++) {
                    const v = voltages[i].value;
                    // min/max are null until a module is valid, fall back to the current voltage
                    const lo = Number.isFinite(voltagesmin[i]) ? voltagesmin[i] : v;
                    const hi = Number.isFinite(voltagesmax[i]) ? voltagesmax[i] : v;
                    const colour = voltages[i].itemStyle.color;
                    const bankColour = colours[bank[i]];
                    total += v;

                    // Candlestick value order is [open, close, lowest, highest]
                    candleRange.push({
                        value: [lo, hi, lo, hi],
                        itemStyle: { color: bankColour + '59', color0: bankColour + '59', borderColor: bankColour, borderColor0: bankColour, borderColorDoji: bankColour }
                    });
                    candleCurrent.push({
                        value: [v, v, v, v],
                        itemStyle: { color: colour, color0: colour, borderColor: colour, borderColor0: colour, borderColorDoji: colour, borderWidth: 4 }
                    });
                }

                // 'average' markLine type does not apply to candlestick data, so use a fixed y value
                candleMarkLine = markLines.map(function (m) {
                    if (m.type !== 'average') { return m; }
                    const avg = to > from ? Math.round(total / (to - from) * 1000) / 1000 : 0;
                    return { name: m.name, yAxis: avg, lineStyle: m.lineStyle, label: m.label };
                });
            }

            chart.setOption({
                xAxis: { data: labels.slice(from, to) },
                yAxis: compact
                    ? [{ gridIndex: 0, min: minVoltage, max: maxVoltage }, {}, { gridIndex: 1, min: tempMin, max: tempMax }]
                    : [{ gridIndex: 0, min: minVoltage, max: maxVoltage }]
                // markLine belongs to the series - a top-level markLine is ignored by ECharts
                , series: [{ name: 'Voltage', data: candle ? [] : voltages.slice(from, to), markLine: { data: candle ? [] : markLines } }
                    , { name: 'Range', data: candleRange }
                    , { name: 'Current', data: candleCurrent, markLine: { data: candleMarkLine } }
                    , { name: 'Min V', data: voltagesmin.slice(from, to), symbolSize: minMaxSymbol }
                    , { name: 'Max V', data: voltagesmax.slice(from, to), symbolSize: minMaxSymbol }
                    , { name: 'Bypass', data: pwm.slice(from, to) }
                    , { name: 'BypassTemperature', data: tempint.slice(from, to) }
                    , { name: 'CellTemperature', data: tempext.slice(from, to) }]
            });
        };

        if (window.g1 != null && $('#graph1').css('display') != 'none') {
            fillCellChart(g1, 0, voltages.length, markLineData);
        }

        // Per bank view: one chart for each bank, all on the same voltage scale
        if (!banksOn && gBanks.length > 0) {
            // Not showing banks any more, free the charts
            disposeBankCharts();
        }
        if (banksOn && jsondata.voltages && jsondata.banks > 0 && voltages.length >= jsondata.banks * jsondata.seriesmodules) {
            const perBank = jsondata.seriesmodules;
            if (gBanks.length !== jsondata.banks || graphBankCellCount !== perBank) {
                disposeBankCharts();
                graphBankCellCount = perBank;
                const container = document.getElementById('graphBanks');
                const chartDivs = [];
                for (let b = 0; b < jsondata.banks; b++) {
                    // A heading above each chart
                    const card = document.createElement('div');
                    card.className = 'bankcard';
                    const heading = document.createElement('div');
                    heading.className = 'banktitle';
                    heading.appendChild(document.createTextNode('Bank ' + b));
                    const div = document.createElement('div');
                    div.className = 'bankchart';
                    card.appendChild(heading);
                    card.appendChild(div);
                    container.appendChild(card);
                    chartDivs.push(div);
                }

                if (bankObserver == null && window.ResizeObserver) {
                    bankObserver = new ResizeObserver(function (entries) {
                        entries.forEach(function (e) {
                            const c = echarts.getInstanceByDom(e.target);
                            if (c) { c.resize(); }
                        });
                    });
                }

                // Only create the charts once every card is in the grid, a chart takes the size
                // of its cell when it is created and the cells shrink as more cards are added
                for (let b = 0; b < chartDivs.length; b++) {
                    const chart = echarts.init(chartDivs[b]);
                    // Only the average line, the bank dividers are not needed
                    chart.setOption(buildCellChartOption([markLineData[0]], perBank, true));
                    gBanks.push(chart);
                    if (bankObserver != null) { bankObserver.observe(chartDivs[b]); }
                }
            }
            for (let b = 0; b < gBanks.length; b++) {
                fillCellChart(gBanks[b], b * perBank, (b + 1) * perBank, [markLineData[0]], true);
            }
        }

        if (window.g2 != null && $('#graph2').css('display') != 'none' && voltages.length >= jsondata.banks * jsondata.seriesmodules) {
            //Format the data to show as 3D Bar chart
            var cells3d = [];
            var banks3d = [];

            for (let seriesmodules = 0; seriesmodules < jsondata.seriesmodules; seriesmodules++) {
                cells3d.push({ value: 'Cell ' + seriesmodules, textStyle: { color: themeToken('chart-axis-label') } });
            }

            var data3d = [];
            var cell = 0;
            for (let bankNumber = 0; bankNumber < jsondata.banks; bankNumber++) {
                banks3d.push({ value: 'Bank ' + bankNumber, textStyle: { color: themeToken('chart-axis-label') } });
                //Build up 3d array for cell data
                for (let seriesmodules = 0; seriesmodules < jsondata.seriesmodules; seriesmodules++) {
                    data3d.push({ value: [seriesmodules, bankNumber, voltages[cell].value], itemStyle: voltages[cell].itemStyle });
                    cell++;
                }
            }

            g2.setOption({
                xAxis3D: { data: cells3d },
                yAxis3D: { data: banks3d },
                zAxis3D: { min: minVoltage, max: maxVoltage },
                series: [{ data: data3d }]

                , grid3D: {
                    boxWidth: 20 * jsondata.seriesmodules > 200 ? 200 : 20 * jsondata.seriesmodules,
                    boxDepth: 20 * jsondata.banks > 100 ? 100 : 20 * jsondata.banks
                }
            }

            );
        }

    }//end homepage visible

    $("#homePage").css({ opacity: 1.0 });
    $("#loading").hide();

    loadVisibleTileData();
}

function queryBMS() {
    $.getJSON("/api/monitor2", function (jsondata) {
        try {
            lastMonitorData = jsondata;
            updateChart(jsondata);
        } catch (e) {
            // Never let one bad/unexpected response stop the polling loop
            console.error("updateChart failed", e);
        } finally {
            //Call again in a few seconds
            setTimeout(queryBMS, 3500);
        }
    }).fail(function (jqXHR, textStatus, errorThrown) {

        if (jqXHR.status == 400 && jqXHR.responseJSON && jqXHR.responseJSON.error === "Invalid cookie") {
            // Session cookie no longer valid - polling stops, user must reload the page
            if ($("#warningXSS").data("notify") == undefined) {
                $("#warningXSS").data("notify", 1);
                $.notify($("#warningXSS").text(), { autoHide: false, className: 'error' });
            }
        } else {
            //Other type of error
            $("#iperror").show();
            //Try again in a few seconds (2 seconds if errored)
            setTimeout(queryBMS, 2000);
            $("#loading").hide();
        }
        //Dim the main home page graph
        $("#homePage").css({ opacity: 0.1 });
    });
}

$(window).on('resize', function () {
    if (g1 != null && g1 != undefined && $('#homePage').is(':visible')) { g1.resize(); }
    if (g2 != null && g2 != undefined && $('#homePage').is(':visible')) { g2.resize(); }
    if ($('#homePage').is(':visible')) { gBanks.forEach(function (c) { c.resize(); }); }
});

$(function () {
    showFriendlyName();
    $("#loading").show();
    $("#avrprogconfirm").hide();
    $(".stat").hide();

    //Re-show this as pagecode would have hidden it
    $("#graphOptions").show();

    $("#more").on("click"
        , function (e) {
            e.preventDefault();
            $("#myNav").height("90%");
        });

    $("#closebtn").on("click"
        , function (e) {
            e.preventDefault();
            $("#myNav").height("0%");
        });

    //Populate all the setting rules with relay select lists
    $.each($(".settings table tbody tr td:empty"), function (index, value) {
        $.each([1, 2, 3, 4], function (index1, relay) {
            $(value).append('<select id="rule' + (index) + 'relay' + relay + '" class="rule" name="rule' + (index) + 'relay' + relay + '"><option>On</option><option>Off</option><option>X</option></select>');
        });
    }
    );

    $(".rule").on("change", function () {
        let origv = $(this).attr("data-origv")
        if (origv !== this.value) {
            $(this).addClass("modified");
        } else {
            $(this).removeClass("modified");
        }
    });

    $("#labelMaxModules").text(MAXIMUM_NUMBER_OF_SERIES_MODULES);
    for (let n = 1; n <= MAXIMUM_NUMBER_OF_SERIES_MODULES; n++) {
        $("#totalSeriesModules").append('<option>' + n + '</option>')
    }
    for (let n = MAXIMUM_NUMBER_OF_BANKS - 1; n >= 0; n--) {
        $("#totalBanks").prepend('<option>' + (n + 1) + '</option>')
        $("#info").prepend('<div id="range' + n + '" class="stat"><span class="x t">Range ' + n + ':</span><span class="x v"></span></div>');
        $("#info").prepend('<div id="voltage' + n + '" class="stat"><span class="x t">Voltage ' + n + ':</span><span class="x v"></span></div>');

        $("#voltage" + n).hide();
        $("#range" + n).hide();
    }

    applyGraphMode();

    // Redraw now with the last data, rather than waiting for the next poll
    function redrawGraph() {
        if (lastMonitorData != null) {
            try {
                updateChart(lastMonitorData);
            } catch (e) {
                console.error("updateChart failed", e);
            }
        }
    }

    // Chart style: Bar, Candle or 3D
    $("#graphOptions a").on('click', function (event) {
        event.preventDefault();
        // Use the element id, the link text may be translated
        let choice = this.id.replace('view', '');
        if (choice === '3d' && window.Graph3DAvailable !== true) {
            $.notify("3d charts not available", { autoHide: true, className: 'error' });
            return;
        }
        if (choice !== 'candle' && choice !== '3d') { choice = 'bar'; }
        graphMode = choice;
        applyGraphMode();
        redrawGraph();
    });

    // Banks: one chart per bank instead of one chart of every cell, works with Bar and Candle
    $("#viewbanks").on('change', function () {
        graphBanks = this.checked;
        try {
            if (graphBanks) {
                localStorage.setItem(GRAPH_BANKS_STORAGE_KEY, '1');
            } else {
                localStorage.removeItem(GRAPH_BANKS_STORAGE_KEY);
            }
        } catch (e) {
            // Storage blocked - the choice still applies until the page is reloaded
        }
        applyGraphMode();
        redrawGraph();
    });

    function calibUpdateSummary(values) {
        $('#calibCount').text(values.length + ' / ' + CALIB_SAMPLES);
        if (values.length === 0) { return null; }
        const avg = values.reduce((a, b) => a + b, 0) / values.length;
        $('#calibAvg').text(avg.toFixed(1) + ' mV');
        $('#calibRange').text(Math.min(...values) + ' – ' + Math.max(...values) + ' mV');
        return avg / 1000.0;
    }

    // Calibration calculator
    // The controller sends CALIB_SAMPLES voltage requests for the selected module in one go and collects
    // the replies. Modules report whole (truncated) millivolts, averaging several readings gives a
    // sub-millivolt result, so after saving the module reliably shows the voltage measured with the meter.
    $('#CalculateCalibration').on('click', function () {
        const btn = $(this);
        const txt = calibText();
        // Always start from the multiplier stored in the module when "Configure" was clicked
        const baseCalib = parseFloat(btn.data('baseCalib'));
        const baseReading = parseFloat(btn.data('baseReading'));
        const actualV = parseFloat($("#ActualVoltage").val());
        const cellid = parseInt($('#m').val());
        if (!(baseCalib > 0) || !(actualV > 0) || isNaN(cellid)) {
            return false;
        }

        calibPanelReset(baseCalib);
        $('#calibTarget').text((actualV * 1000).toFixed(0) + ' mV');

        function finish(avgV, hint) {
            // Truncated readings are on average 0.5 mV below the true voltage, so add 0.5 mV to the
            // average and aim for the middle of the target millivolt (target + 0.5 mV)
            const result = (baseCalib / (avgV + 0.0005)) * (actualV + 0.0005);
            $("#Calib").val(result.toFixed(5)).addClass('calchanged');
            $('#calibNew').text(result.toFixed(5));
            $('#calibHint').text(hint);
            btn.prop('disabled', false);
        }

        let shown = 0;
        function show(values) {
            for (; shown < values.length && shown < CALIB_SAMPLES; shown++) {
                $('#calibRows tr').removeClass('calnew');
                $('#calibRows tr').eq(shown).addClass('calnew').find('td:last-child').text(values[shown]);
            }
            return calibUpdateSummary(values.slice(0, CALIB_SAMPLES));
        }

        function giveUp(values) {
            if (values.length > 0) {
                finish(show(values), txt.fallback);
            } else if (baseReading > 0) {
                finish(baseReading, txt.fallback);
            } else {
                $('#calibHint').text(txt.none);
                btn.prop('disabled', false);
            }
        }

        const started = Date.now();
        function poll(first) {
            $.getJSON("/api/modules", first ? { c: cellid, s: CALIB_SAMPLES } : { c: cellid })
                .done(function (d) {
                    const values = d.settings.cap || [];
                    const avg = show(values);
                    if (values.length >= CALIB_SAMPLES) { finish(avg, txt.done); return; }
                    if (Date.now() - started > CALIB_TIMEOUT_MS) { giveUp(values); return; }
                    setTimeout(poll, 300, false);
                })
                .fail(function () {
                    if (Date.now() - started > CALIB_TIMEOUT_MS) { giveUp([]); return; }
                    setTimeout(poll, 1000, false);
                });
        }

        btn.prop('disabled', true);
        $('#calibHint').text(txt.start);
        poll(true);
        return true;
    });

    $("#home").on('click', function () {
        setActiveMenu(this);
        $(".graphs").show();
        applyGraphMode();
        $("#info .stat").not(".vistile").hide();
        $("#info .vistile").not(".hide").show();
        switchPage("#homePage");
        if (g1 != null) {
            // Graph is only created after the first data arrives
            g1.resize();
        }
        refreshVisibleTiles();

        $('#graphOptions').show();

        return true;
    });

    $("#tiles").on('click', function () {
        setActiveMenu(this);
        //Use the home page for the grid, but hide graphs
        switchPage("#homePage");
        $(".graphs").hide();
        $("#graph1").hide();
        $("#graph2").hide();
        $("#graphOptions").hide();
        //Show all statistic panels (which are not forced hidden) as a vertical list with checkboxes
        $("body").addClass("tilesedit");
        $(".info .stat").each(function () {
            $(this).find(".tilechk").prop("checked", $(this).hasClass("vistile"));
        });
        $(".info .stat").not(".hide").show();
        return true;
    });


    // Event log: rule/relay/error/warning/charge mode changes.
    // A language file can override any of these texts with "var eventTexts = { ... }"
    function eventT() {
        const en = {
            rule: "Rule:", triggered: "triggered", cleared: "cleared",
            threshold: "threshold", hysteresis: "hysteresis",
            // Timer rules: the two values are a start and an end time
            timerStart: "start", timerEnd: "end",
            noValidData: "no valid data", rulesReset: "rules reset",
            relay: "Relay", on: "on", off: "off", pulsed: "pulsed",
            byRule: "by rule:", defaultState: "default state, no rule active",
            error: "Error:", errorCleared: "Error cleared:",
            warning: "Warning:", warningCleared: "Warning cleared:",
            chargeMode: "Charge mode", to: "to",
            logCleared: "Event log cleared",
            controllerStart: "Controller start", resetReason: "reset reason:",
            start: "Start", confirmClear: "Clear the event log?",
            chargeModes: ['standard', 'absorb', 'floating', 'dynamic', 'stopped'],
            // esp_reset_reason_t
            resetReasons: ['unknown', 'power on', 'external pin', 'software restart (e.g. OTA)', 'crash (panic)',
                'interrupt watchdog', 'task watchdog', 'other watchdog', 'deep sleep', 'brownout', 'SDIO'],
            // InternalErrorCode, index 0 = no error
            errors: ['', 'communications error', 'module count mismatch', 'too many modules',
                'waiting for modules to reply', 'zero volt module', 'controller out of memory', 'emergency stop'],
            // InternalWarningCode, index 0 = no warning
            warnings: ['', 'module bypass voltage differs from global setting',
                'module bypass temperature differs from global setting', 'modules have mixed code versions',
                'modules have mixed board versions', 'logging enabled but no SD card', 'AVR programming mode enabled',
                'charging prevented', 'discharging prevented', 'external cell temperature sensor missing']
        };
        return (typeof eventTexts !== 'undefined') ? $.extend({}, en, eventTexts) : en;
    }

    // Rule name as on the Rules page (already translated by the language file), without the unit.
    // Falls back to the name from the controller.
    function eventRuleName(id, fallback) {
        const label = $("label[for='rule" + id + "value']").first().text().replace(/\s+/g, ' ').trim();
        if (label === '') return fallback;
        return label.replace(/\s*\((mV|A|Amps)\)$/, '').replace(/\s*°C$/, '');
    }

    function eventCodeName(list, id, fallback) {
        return (list && list[id]) ? list[id] : fallback;
    }

    // Unit of each rule value, same order as "enum Rule" (and as the Rules page)
    const eventRuleUnits = ['', '', ' A', ' mV', ' mV', ' °C', ' °C', ' °C', ' °C',
        ' mV', ' mV', ' mV', ' mV', ' mV', 'time', 'time'];

    function ruleValueText(rule, v) {
        const unit = eventRuleUnits[rule];
        if (unit === 'time') {
            // Timer rules: minutes since midnight
            return String(Math.floor(v / 60)).padStart(2, '0') + ":" + String(v % 60).padStart(2, '0');
        }
        return v + (unit || '');
    }

    // RuleChangeReason in e.a: 0 = threshold crossed, 1 = no valid data, 2 = all rules reset
    function ruleChangeText(e, triggered, t) {
        if (e.a === 1) return " (" + t.noValidData + ")";
        if (e.a === 2) return " (" + t.rulesReset + ")";
        // e.m is the measured value, missing for rules without one (emergency stop, BMS error)
        const measured = (e.m !== undefined) ? ruleValueText(e.id, e.m) + ", " : "";
        const isTimer = eventRuleUnits[e.id] === 'time';
        const label = triggered ? (isTimer ? t.timerStart : t.threshold) : (isTimer ? t.timerEnd : t.hysteresis);
        return " (" + measured + label + " " + ruleValueText(e.id, e.v) + ")";
    }

    function eventText(e) {
        const t = eventT();
        switch (e.ty) {
            case 1: return t.rule + " " + eventRuleName(e.id, e.n) + " " + t.triggered + ruleChangeText(e, true, t);
            case 2: return t.rule + " " + eventRuleName(e.id, e.n) + " " + t.cleared + ruleChangeText(e, false, t);
            case 3: return t.relay + " " + (e.id + 1) + " " + (e.a === 2 ? t.pulsed : (e.a ? t.on : t.off))
                + (e.n ? " " + t.byRule + " " + eventRuleName(e.c, e.n) : " (" + t.defaultState + ")");
            case 4: return t.error + " " + eventCodeName(t.errors, e.id, e.n);
            case 5: return t.errorCleared + " " + eventCodeName(t.errors, e.id, e.n);
            case 6: return t.warning + " " + eventCodeName(t.warnings, e.id, e.n);
            case 7: return t.warningCleared + " " + eventCodeName(t.warnings, e.id, e.n);
            case 8: return t.chargeMode + " " + eventCodeName(t.chargeModes, e.a, e.a) + " " + t.to + " "
                + eventCodeName(t.chargeModes, e.id, e.id);
            case 9: return t.logCleared;
            case 10: return t.controllerStart + " " + e.v + ", " + t.resetReason + " "
                + eventCodeName(t.resetReasons, e.id, e.id);
            default: return "Event " + e.ty;
        }
    }

    // Before NTP has set the clock the controller time is around 1970, show the start number
    // and the time since that start instead, e.g. "Start 3 + 00:12:05"
    function eventTime(e) {
        if (e.t >= 1577836800) {
            return new Date(e.t * 1000).toLocaleString();
        }
        const pad = function (v) { return String(v).padStart(2, '0'); };
        const days = Math.floor(e.up / 86400);
        const hms = pad(Math.floor(e.up / 3600) % 24) + ":" + pad(Math.floor(e.up / 60) % 60) + ":" + pad(e.up % 60);
        return eventT().start + " " + e.s + " + " + (days > 0 ? days + "d " : "") + hms;
    }

    function loadEvents() {
        $.getJSON("/api/events", function (data) {
            const body = $("#eventsTable tbody").empty();
            $.each(data.events, function (index, e) {
                const row = $("<tr></tr>");
                row.append($("<td></td>").text(eventTime(e)));
                row.append($("<td></td>").text(eventText(e)));
                body.append(row);
            });
        }).fail(function () { showRequestFailed(); });
    }

    $("#clearevents").on('click', function () {
        if (!confirm(eventT().confirmClear)) {
            return;
        }
        $.ajax({
            type: 'POST',
            url: '/post/clearevents',
            data: $.param({ clear: 1 }),
            success: function () { loadEvents(); },
            error: function () { showFailure(); },
        });
    });

    $("#history").on('click', function () {
        setActiveMenu(this);
        switchPage("#historyPage");

        loadEvents();

        $.getJSON("/api/history",
            function (data) {
                $("#historyTable tbody").empty();

                for (var index = 0; index < data.time.length; index++) {
                    var dt = new Date(data.time[index] * 1000).toLocaleString();
                    var newRowContent = "<tr><td>" + dt + "</td>"
                        + "<td>" + data.voltage[index] + "</td>"
                        + "<td>" + data.current[index] + "</td>"
                        + "<td>" + data.stateofcharge[index] + "</td>"
                        + "<td>" + data.milliamphour_in[index] + "</td>"
                        + "<td>" + data.milliamphour_out[index] + "</td>"
                        + "<td>" + data.highestBankRange[index] + "</td>"
                        + "<td>" + data.address_LowCellV[index] + "</td>"
                        + "<td>" + data.lowestCellVoltage[index] + "</td>"
                        + "<td>" + data.address_HighCellV[index] + "</td>"
                        + "<td>" + data.highestCellVoltage[index] + "</td>"
                        + "<td>" + data.lowestBankVoltage[index] + "</td>"
                        + "<td>" + data.highestBankVoltage[index] + "</td>"
                        + "<td>" + data.lowestExternalTemp[index] + "</td>"
                        + "<td>" + data.highestExternalTemp[index] + "</td>"
                        + "</tr>";
                    $("#historyTable tbody").append(newRowContent);
                }

            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });


    // Core dump: download it without erasing, and a separate erase
    $("#coredumpdownload").on('click', function () {
        window.open('/coredump', '_blank');
    });

    $("#coredumperase").on('click', function () {
        if (!confirm("Erase the core dump from the controller?")) {
            return;
        }
        $.ajax({
            type: 'POST',
            url: '/post/erasecoredump',
            data: $.param({ erase: 1 }),
            success: function (data) {
                showSuccess();
                $("#coredump").hide();
                $("#backtrace").empty();
            },
            error: function (data) {
                showFailure();
            },
        });
    });

    $("#diagbutton").on('click', function () {
        $.getJSON("/api/diagnostic",
            function (data) {

                data.diagnostic.tasks.sort((a, b) => a.hwm - b.hwm);

                $("#MinFreeHeap").html(data.diagnostic.MinFreeHeap);
                $("#FreeHeap").html(data.diagnostic.FreeHeap);
                $("#LargestFreeBlock").html(data.diagnostic.LargestFreeBlock);
                $("#HeapSize").html(data.diagnostic.HeapSize);
                $("#SdkVersion").html(data.diagnostic.SdkVersion);
                $("#NumberRunningTasks").html(data.diagnostic.numtasks);
                $("#tasks").empty();
                $("#tasks").append("<thead><tr><th>Number</th><th>Name</th><th>Stack High Watermark</th></tr></thead>");

                $.each(data.diagnostic.tasks, function (index, value) {
                    $("#tasks").append("<tr><td>" + index + "</td><td>" + value.name + "</td><td>" + value.hwm + "</td></tr>");
                });

                // Reset first, so an erased core dump disappears
                $("#coredump").hide();
                $("#backtrace").empty();

                if (data.diagnostic.coredump) {
                    let cd = data.diagnostic.coredump;
                    $("#coredump").show();
                    $("#coredumptask").html(cd.exc_task + ", cause:0x" + cd.exc_cause);
                    $("#backtrace").empty();
                    var text = "Guru Meditation Error:" + cd.exc_task + "\n";
                    text += "PC: 0x" + cd.exc_pc + "\n";

                    text += "EXC_A: ";
                    for (let index = 0; index < cd.exc_a.length; index++) {
                        text += "0x" + cd.exc_a[index] + " ";
                    }
                    text += "\n";

                    if (cd.epcx) {
                        text += "EPCX: ";
                        for (let index = 0; index < cd.epcx.length; index++) {
                            text += "0x" + cd.epcx[index] + " ";
                        }
                        text += "\n";
                    }

                    text += "EXCCAUSE: 0x" + cd.exc_cause + "\n";
                    text += "EXCVADDR: 0x" + cd.exc_vaddr + "\n";
                    text += "EXCTCB: 0x" + cd.exc_tcb + "\n";
                    text += "EPCX_REG_BITS: 0x" + cd.epcx_reg_bits + "\n";
                    text += "DUMPVER: " + cd.dumpver + "\n";
                    text += "CORRUPTED: " + cd.bt_corrupted + "\n";

                    text += "ELF file SHA256: " + cd.app_elf_sha256 + "\n\nBacktrace: ";

                    for (let index = 0; index < cd.bt_depth; index++) {
                        text += "0x" + cd.backtrace[index] + ":0x0 ";
                    }

                    $("#backtrace").text(text);
                }

                $("#diagnostics").show();

            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });

    $("#about").on('click', function () {
        setActiveMenu(this);
        switchPage("#aboutPage");

        $("#diagnostics").hide();

        $.getJSON("/api/settings",
            function (data) {
                $("#HostName").html("<a href='http://" + data.settings.HostName + "'>" + data.settings.HostName + "</a>");
            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });


    $("#modules").on('click', function () {
        $("#loading").show();

        setActiveMenu(this);
        //Remove existing table
        $("#modulesRows").find("tr").remove();

        $("#settingConfig").hide();

        switchPage("#modulesPage");

        $.getJSON("/api/settings",
            function (data) {
                $("#g1").val(data.settings.bypassovertemp);
                $("#g2").val(data.settings.bypassthreshold);

                $("#modulesPage").show();
            }).fail(function () { showRequestFailed(); }
            );
        return true;
    });

    $("#settings").on('click', function () {
        setActiveMenu(this);

        $("#banksForm").hide();
        $("#settingsPage").show();

        $("#VoltageHigh").val(DEFAULT_GRAPH_MAX_VOLTAGE);
        $("#VoltageLow").val(DEFAULT_GRAPH_MIN_VOLTAGE);
        $("#TFTSleep").val(TFT_SLEEP_SECONDS);
        $("#GraphLabels").val(GRAPH_LABELS);
        $("#FriendlyName").val(FRIENDLY_NAME);
        $("#Theme").val(currentTheme());

        switchPage("#settingsPage");

        $.getJSON("/api/settings",
            function (data) {

                $("#NTPServer").val(data.settings.NTPServerName);
                $("#NTPZoneHour").val(data.settings.TimeZone);
                $("#NTPZoneMin").val(data.settings.MinutesTimeZone);
                $("#NTPDST").prop("checked", data.settings.DST);

                $("#timenow").html(data.settings.datetime);

                $("#totalSeriesModules").val(data.settings.totalseriesmodules);
                $("#totalBanks").val(data.settings.totalnumberofbanks);

                $("#baudrate").empty();
                $("#baudrate").append('<option value="2400">Standard</option>')
                $("#baudrate").append('<option value="5000">5K</option>')
                $("#baudrate").append('<option value="9600">9K6</option>')
                $("#baudrate").append('<option value="10000">10K</option>')

                $("#baudrate").val(data.settings.baudrate);

                $("#interpacketgap").empty();
                for (let index = 2000; index < 10000; index += 500) {
                    $("#interpacketgap").append('<option value="' + index + '">' + index + '</option>')
                }

                $("#interpacketgap").val(data.settings.interpacketgap);
                $("#banksForm").show();



                if (data.settings.hasOwnProperty("run_ip")) {
                    $("#run_ip").val(data.settings.run_ip);
                    $("#run_netmask").val(data.settings.run_netmask);
                    $("#run_gw").val(data.settings.run_gw);
                }

                if (data.settings.hasOwnProperty("run_dns1")) {
                    $("#run_dns1").val(data.settings.run_dns1);
                }
                if (data.settings.hasOwnProperty("run_dns2")) {
                    $("#run_dns2").val(data.settings.run_dns2);
                }
                if (data.settings.hasOwnProperty("HostName")) {
                    $("#run_hostname").val(data.settings.HostName);
                }

                // Manual IP settings
                if (data.settings.man_ip === "0.0.0.0") {
                    $("#new_ip").val(data.settings.run_ip);
                    $("#new_gw").val(data.settings.run_gw);
                    $("#new_netmask").val(data.settings.run_netmask);
                    $("#new_dns1").val(data.settings.run_dns1);
                    $("#new_dns2").val(data.settings.run_dns2);
                } else {
                    $("#new_ip").val(data.settings.man_ip);
                    $("#new_gw").val(data.settings.man_gw);
                    $("#new_netmask").val(data.settings.man_netmask);
                    $("#new_dns1").val(data.settings.man_dns1);
                    $("#new_dns2").val(data.settings.man_dns2);
                }

                $("#networkForm").show();


                $("#rssi_now").val(data.wifi.rssi);
                $("#bssid").val(data.wifi.bssid);
                $("#ssid").val(data.wifi.ssid);

                $("#rssi_low").val(data.wifi.rssi_low);
                $("#sta_start").val(data.wifi.sta_start);
                $("#sta_connected").val(data.wifi.sta_connected);
                $("#sta_disconnected").val(data.wifi.sta_disconnected);
                $("#sta_lost_ip").val(data.wifi.sta_lost_ip);
                $("#sta_got_ip").val(data.wifi.sta_got_ip);

            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });

    function loadRelayRules() {
        $.getJSON("/api/rules",
            function (data) {
                //Rules have loaded
                $("#minutesnow").html(data.timenow);

                //Default relay settings
                $.each(data.relaydefault, function (index2, value2) {
                    var relay_value = "X";
                    if (value2 === true) { relay_value = "On"; }
                    if (value2 === false) { relay_value = "Off"; }
                    $("#defaultrelay" + (index2 + 1)).val(relay_value).attr("data-origv", relay_value).removeClass("modified");
                });

                //Default relay settings
                $.each(data.relaytype, function (index2, value2) {
                    $("#relaytype" + (index2 + 1)).val(value2).attr("data-origv", value2).removeClass("modified");
                });

                //Loop through each rule updating the page
                var allrules = $(".settings table tbody tr td label");
                $.each(data.rules, function (index, value) {
                    $("#rule" + (index) + "value").val(value.value).attr("data-origv", value.value).removeClass("modified");

                    $("#rule" + (index) + "hyst").val(value.hysteresis).attr("data-origv", value.hysteresis).removeClass("modified");

                    //Highlight rules which are active
                    if (value.triggered) {
                        $(allrules[index]).addClass("triggered")
                    } else {
                        $(allrules[index]).removeClass("triggered")
                    }

                    $(allrules[index]).removeClass("disablerule");

                    $.each(value.relays, function (index2, value2) {
                        var relay_value = "X";
                        if (value2 === true) { relay_value = "On"; }
                        if (value2 === false) { relay_value = "Off"; }

                        $("#rule" + (index) + "relay" + (index2 + 1)).val(relay_value).attr("data-origv", relay_value).removeClass("modified");
                    });
                });

                if (data.ControlState != 0xff) {
                    //Controller is not in running state yet, so some rules are disabled
                    $.each([INTERNALRULENUMBER.Individualcellovervoltage,
                    INTERNALRULENUMBER.Individualcellundervoltage,
                    INTERNALRULENUMBER.ModuleOverTemperatureInternal,
                    INTERNALRULENUMBER.ModuleUnderTemperatureInternal,
                    INTERNALRULENUMBER.IndividualcellovertemperatureExternal,
                    INTERNALRULENUMBER.IndividualcellundertemperatureExternal], function (index, value) {
                        $(allrules[value]).addClass("disablerule");
                    });
                }

                $("#rulesForm").show();
            }).fail(function () { showRequestFailed("Read request failed"); }
            );
    }

    $("#rules").on('click', function () {
        setActiveMenu(this);

        $("#rulesForm").hide();

        switchPage("#rulesPage");

        loadRelayRules();
        return true;
    });

    $("#currentmonitor").on('click', function () {
        setActiveMenu(this);

        switchPage("#diybmsCurrentMonitorPage");


        $.getJSON("/api/rs485settings",
            function (data) {
                $("#rs485baudrate").val(data.baudrate);
                $("#rs485databit").val(data.databits);
                $("#rs485parity").val(data.parity);
                $("#rs485stopbit").val(data.stopbits);
            }).fail(function () { showRequestFailed(); }
            );

        refreshCurrentMonitorValues();

        return true;
    });




    $("#currentmonrefresh").on('click', function (e) {
        e.preventDefault();
        refreshCurrentMonitorValues();
    });

    $("#integration").on('click', function () {
        setActiveMenu(this);

        switchPage("#integrationPage");

        $("#mqttForm").hide();
        $("#influxForm").hide();

        $.getJSON("/api/integration",
            function (data) {

                $("#mqttEnabled").prop("checked", data.mqtt.enabled);
                $("#mqttBasicReporting").prop("checked", data.mqtt.basiccellreporting);
                $("#mqttTopic").val(data.mqtt.topic);
                $("#mqttUri").val(data.mqtt.uri);
                $("#mqttUsername").val(data.mqtt.username);
                $("#mqttPassword").val("");

                $("#mqttConnected").val(data.mqtt.connected);
                $("#mqttErrConnCount").val(data.mqtt.err_conn_count);
                $("#mqttErrTransCount").val(data.mqtt.err_trans_count);
                $("#mqttConnCount").val(data.mqtt.conn_count);
                $("#mqttDiscCount").val(data.mqtt.disc_count);

                $("#influxEnabled").prop("checked", data.influxdb.enabled);
                $("#influxUrl").val(data.influxdb.url);
                $("#influxDatabase").val(data.influxdb.bucket);
                $("#influxToken").val(data.influxdb.apitoken);
                $("#influxOrgId").val(data.influxdb.orgid);
                $("#influxFreq").val(data.influxdb.frequency);

                $("#haUrl").val(window.location.origin + "/ha");
                $("#haAPI").val(data.ha.api);

                $("#haForm").show();
                $("#mqttForm").show();
                $("#influxForm").show();
            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });



    $("#mount").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/sdmount',
            data: $.param({ mount: 1 }),
            success: function (data) {
                //Refresh the storage page
                $("#storage").trigger("click");
            },
            error: function (data) {
                showFailure();
            },
        });
    });


    $("#savewifi").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/wificonfigtofile',
            data: $.param({ save: 1 }),
            success: function (data) {
                //Refresh the storage page
                showSuccess();
            },
            error: function (data) {
                showFailure();
            },
        });
    });

    $("#saveconfig").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/saveconfigtofile',
            data: $.param({ save: 1 }),
            success: function (data) {
                //Refresh the storage page
                showSuccess();
                $("#storage").trigger("click");
            },
            error: function (data) {
                showFailure();
            },
        });
    });


    $("#unmount").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/sdunmount',
            data: $.param({ unmount: 1 }),
            success: function (data) {
                //Refresh the storage page
                $("#storage").trigger("click");
            },
            error: function (data) {
                showFailure();
            },
        });
    });


    $("#AVRProgDisable").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/disableavrprog',
            data: { 'enable': 0 },
            timeout: 10000
        })
            .done(
                function (data) {
                    setButtonEnabled("#AVRProgEnable", true);
                    setButtonEnabled("#AVRProgDisable", false);
                    setButtonEnabled("#ProgAVR", false);
                    setButtonEnabled("#ProgAVRCancel", false);
                    //Allow warning to trigger again
                    $("#warningXSS").removeData("notify");
                })
            .fail(function (data) {
                $("#avrinfo").html("Failed");
            });

        return true;
    });

    $("#AVRProgEnable").on('click', function () {
        $.ajax({
            type: 'POST',
            url: '/post/enableavrprog',
            data: { 'enable': 1 },
            timeout: 10000
        })
            .done(
                function (data) {
                    setButtonEnabled("#AVRProgEnable", false);
                    setButtonEnabled("#AVRProgDisable", true);
                    setButtonEnabled("#ProgAVR", true);
                    setButtonEnabled("#ProgAVRCancel", true);
                })
            .fail(function (data) {
                $("#avrinfo").html("Failed");
            });

        return true;
    });

    $("#ProgAVRCancel").on('click', function () {
        $("#avrprogconfirm").hide();
        $("#avrinfo").empty();
        return true;
    });

    $("#ProgAVR").on('click', function () {
        setButtonEnabled("#ProgAVR", false);
        setButtonEnabled("#ProgAVRCancel", false);
        $("#avrinfo").empty();

        $.ajax({
            type: 'POST',
            url: '/post/avrprog',
            data: { file: $("#selectedavrindex").val() },
            //Wait up to 30 seconds
            timeout: 30000
        })
            .done(
                function (data) {
                    $("#avrinfo").html(data.message);
                    if (data.started) {
                        setTimeout(avrProgrammingStatsUpdate, 250, 20);
                    }
                })
            .fail(function (data) {
                $("#avrinfo").html("Failed");
            })
            .always(function (data) {
                setButtonEnabled("#ProgAVR", true);
                setButtonEnabled("#ProgAVRCancel", true);
            });

        return true;
    });

    $("#utility").on('click', function () {
        setActiveMenu(this);
        switchPage("#utilityPage");

        $("#setsoc").val(75.5);
        otaRefreshCurrent();
    });

    function otaSetBar(pct, busy) {
        $("#otaprog").show().toggleClass("busy", !!busy);
        $("#otaprog > div").css("width", pct + "%");
    }

    // Show running partition (app0/app1) and uptime next to the firmware version
    function otaShowCurrent(d) {
        var v = $("#otaver").text();
        if (v.length > 8) { $("#otaver").text(v.substring(0, 8)).attr("title", v); }
        if (d && d.part !== undefined) {
            $("#otacur").text(", partition " + d.part + ", uptime " + Math.max(0, Math.round(d.uptime || 0)) + " s");
        }
        if (d && d.max) { otaMaxSize = d.max; }

        // The other bank holds the previous firmware, if there is one
        if (d && d.part !== undefined) {
            $("#otabankcur").text(d.part);
        }
        if (d && d.prevpart) {
            $("#otabankprev").text(d.prevpart);
            $("#OtaSwap").prop("disabled", false);
        } else {
            $("#otabankprev").text("none");
            $("#OtaSwap").prop("disabled", true);
        }
    }

    var otaMaxSize = 0;

    // After a firmware upload or "Restart Controller": wait until the controller has restarted,
    // then reload the page. Restarted = uptime smaller than the time we have been waiting, or
    // "Invalid cookie" (HTTP 400, the controller uses a new session key after a restart).
    //   started   Date.now() when the restart was requested
    //   info      element for the status messages
    //   onTimeout called if the controller has not come back after 60 s (re-enable buttons etc.)
    function ctrlWaitForRestart(started, info, onTimeout) {
        var waited = Math.round((Date.now() - started) / 1000);
        var next = function () {
            if (waited >= 60) {
                $(info).text("Controller did not come back within 60 s - check the display or power cycle the controller, then refresh the page (F5).");
                if (onTimeout) { onTimeout(); }
                return;
            }
            $(info).text("Controller is restarting ... " + waited + " s");
            setTimeout(ctrlWaitForRestart, 1000, started, info, onTimeout);
        };
        $.ajax({ type: "GET", url: "/api/otastatus", dataType: "json", timeout: 2000, cache: false })
            .done(function (d) {
                if (d && d.uptime !== undefined && d.uptime <= waited + 5) {
                    $(info).text("Controller has restarted (partition " + d.part + ") - reloading page ...");
                    setTimeout(function () { location.reload(); }, 1500);
                    return;
                }
                next();
            })
            .fail(function (x) {
                if (x && x.status == 400) {
                    $(info).text("Controller has restarted - reloading page ...");
                    setTimeout(function () { location.reload(); }, 1000);
                    return;
                }
                next();
            });
    }

    function otaRefreshCurrent() {
        $.ajax({ type: "GET", url: "/api/otastatus", dataType: "json", timeout: 3000, cache: false }).done(otaShowCurrent);
    }

    // Switch back to the firmware that was running before the last update
    $("#OtaSwap").on('click', function () {
        if (!confirm("Switch back to the previous firmware? The controller restarts afterwards.")) { return true; }
        var t0 = Date.now();
        $("#OtaSwap").prop("disabled", true);
        $("#otaswapinfo").text("Switching ...");
        $.ajax({ type: 'POST', url: '/post/swapfirmware', data: $.param({ swap: 1 }), dataType: 'json', timeout: 8000 })
            .done(function (d) {
                if (d && d.success) {
                    $("#otaswapinfo").text("Restart requested ...");
                    setTimeout(ctrlWaitForRestart, 2000, t0, "#otaswapinfo", function () { otaRefreshCurrent(); });
                } else {
                    $("#otaswapinfo").text((d && d.message) || "The switch was refused");
                    otaRefreshCurrent();
                }
            })
            .fail(function () {
                $("#otaswapinfo").text("The request failed - refresh the page (F5) and check which firmware is running.");
                otaRefreshCurrent();
            });
        return true;
    });

    $("#OtaUpload").on('click', function () {
        var f = $("#otafile")[0].files[0];
        if (!f) { $("#otainfo").text("Please select the firmware file first."); return true; }
        if (otaMaxSize > 0 && f.size > otaMaxSize) { $("#otainfo").text("File is too large for the OTA partition - is this the full flash image? Please use the over-the-air image."); return true; }
        if (!confirm("Upload '" + f.name + "' to the controller? The controller restarts afterwards.")) { return true; }
        var xhr = new XMLHttpRequest();
        xhr.open("POST", "/ota?xss=" + encodeURIComponent(XSS_KEY), true);
        xhr.setRequestHeader("Content-Type", "application/octet-stream");
        otaSetBar(0, true);
        $("#otainfo").text("Connecting ...");
        $("#OtaUpload").prop('disabled', true);
        xhr.upload.onprogress = function (e) {
            if (e.lengthComputable) {
                var p = Math.round(100 * e.loaded / e.total);
                otaSetBar(Math.max(2, Math.min(p, 99)), p >= 99);
                $("#otainfo").text(p >= 99 ? "Checking firmware ..." : "Uploading and writing ... " + p + " %");
            }
        };
        xhr.onload = function () {
            var d;
            try { d = JSON.parse(xhr.responseText); } catch (e) { d = { ok: 0, message: "Error HTTP " + xhr.status }; }
            if (d.ok) {
                otaSetBar(100, true);
                $("#otainfo").text(d.message);
                var t0 = Date.now();
                setTimeout(ctrlWaitForRestart, 2000, t0, "#otainfo", function () {
                    otaSetBar(100, false);
                    $("#OtaUpload").prop('disabled', false);
                });
            } else {
                otaSetBar(0, false);
                $("#otainfo").text(d.message);
                $("#OtaUpload").prop('disabled', false);
            }
        };
        xhr.onerror = function () { otaSetBar(0, false); $("#otainfo").text("Upload failed - refresh the page and try again."); $("#OtaUpload").prop('disabled', false); };
        xhr.send(f);
        return true;
    });


    $("#avrprogrammer").on('click', function () {
        setActiveMenu(this);
        switchPage("#avrprogPage");

        $.getJSON("/api/avrstorage",
            function (data) {
                $("#avrprog").empty();
                $("#avrprogconfirm").hide();
                $("#selectedavrindex").val("");

                if (data.ProgModeEnabled == true) {
                    //Programming mode enabled
                    setButtonEnabled("#AVRProgEnable", false);
                    setButtonEnabled("#AVRProgDisable", true);

                    setButtonEnabled("#ProgAVR", true);
                    setButtonEnabled("#ProgAVRCancel", true);
                } else {
                    setButtonEnabled("#AVRProgEnable", true);
                    setButtonEnabled("#AVRProgDisable", false);
                    setButtonEnabled("#ProgAVR", false);
                    setButtonEnabled("#ProgAVRCancel", false);
                }

                if (data.avrprog.avrprog) {
                    $.each(data.avrprog.avrprog, function (index, value) {

                        var li = document.createElement("li");
                        $("#avrprog").append(li);

                        var aref = $("<a href='#'>").attr("data-index", index).text(value.board + " (" + value.ver + ")").on("click",

                            function (event) {
                                event.preventDefault();
                                $("#avrprogconfirm").show();
                                $("#selectedavrindex").val($(this).data("index"));
                            }
                        );

                        $(li).append(aref);
                    });
                }
            }).fail(function () { showRequestFailed(); }
            );

        return true;
    });


    $("#charging").on('click', function () {
        setActiveMenu(this);
        switchPage("#chargingPage");
        $.getJSON("/api/chargeconfig",
            function (data) {

                $("#protocol").val(data.chargeconfig.protocol);
                $("#canbusinverter").val(data.chargeconfig.canbusinverter);
                $("#canbusbaud").val(data.chargeconfig.canbusbaud);
                $("#nominalbatcap").val(data.chargeconfig.nominalbatcap);
                $("#nominalcellmv").val(data.chargeconfig.nominalcellmv);

                $("#expected_cycles").val(data.chargeconfig.expectedlifetime_cycles);
                $("#eol_capacity").val(data.chargeconfig.eol_capacity);
                $("#total_ah_charge").val(Math.trunc(data.chargeconfig.total_mah_charge / 1000));
                $("#total_ah_discharge").val(Math.trunc(data.chargeconfig.total_mah_discharge / 1000));
                $("#estimate_bat_cycle").val(data.chargeconfig.estimatebatterycycle);
                // stateofhealth arrives as null if the controller calculated NaN/infinity (JSON has no NaN)
                $("#stateofhealth").val(data.chargeconfig.stateofhealth == null ? "" : data.chargeconfig.stateofhealth.toFixed(2));

                $("#chargevolt").val((data.chargeconfig.chargevolt / 10.0).toFixed(1));
                $("#chargecurrent").val((data.chargeconfig.chargecurrent / 10.0).toFixed(1));
                $("#dischargecurrent").val((data.chargeconfig.dischargecurrent / 10.0).toFixed(1));
                $("#dischargevolt").val((data.chargeconfig.dischargevolt / 10.0).toFixed(1));

                $("#cellminmv").val(data.chargeconfig.cellminmv);
                $("#cellmaxmv").val(data.chargeconfig.cellmaxmv);
                $("#kneemv").val(data.chargeconfig.kneemv);
                $("#sensitivity").val((data.chargeconfig.sensitivity / 10.0).toFixed(1));

                $("#cur_val1").val((data.chargeconfig.cur_val1 / 10.0).toFixed(1));
                $("#cur_val2").val((data.chargeconfig.cur_val2 / 10.0).toFixed(1));

                $("#cellmaxspikemv").val(data.chargeconfig.cellmaxspikemv);

                $("#chargetemplow").val(data.chargeconfig.chargetemplow);
                $("#chargetemphigh").val(data.chargeconfig.chargetemphigh);
                $("#dischargetemplow").val(data.chargeconfig.dischargetemplow);
                $("#dischargetemphigh").val(data.chargeconfig.dischargetemphigh);

                $("#absorptimer").val(data.chargeconfig.absorptimer);
                $("#floattimer").val(data.chargeconfig.floattimer);
                $("#socresume").val(data.chargeconfig.socresume);
                $("#floatvolt").val((data.chargeconfig.floatvolt / 10.0).toFixed(1));


                $("#stopchargebalance").prop("checked", data.chargeconfig.stopchargebalance);
                $("#socoverride").prop("checked", data.chargeconfig.socoverride);
                $("#socforcelow").prop("checked", data.chargeconfig.socforcelow);
                $("#dynamiccharge").prop("checked", data.chargeconfig.dynamiccharge);
                $("#preventcharging").prop("checked", data.chargeconfig.preventcharging);
                $("#preventdischarge").prop("checked", data.chargeconfig.preventdischarge);

                DrawChargingGraph();

            }).fail(function () {
                showRequestFailed();
            }
            );

        return true;
    });
    $("#storage").on('click', function () {
        setActiveMenu(this);
        switchPage("#storagePage");

        $.getJSON("/api/storage",
            function (data) {

                //Allow warning to trigger again
                $("#warning5").removeData("notify");

                $("#loggingEnabled").prop("checked", data.storage.logging);
                $("#loggingFreq").val(data.storage.frequency);

                if (data.storage.sdcard.available) {
                    $("#sdcardmissing").hide();
                } else { $("#sdcardmissing").show(); }

                $("#sdcard_total").html(Number(data.storage.sdcard.total).toLocaleString());
                $("#sdcard_used").html(Number(data.storage.sdcard.used).toLocaleString());

                if (data.storage.sdcard.total > 0) {
                    $("#sdcard_used_percent").html(((data.storage.sdcard.used / data.storage.sdcard.total) * 100).toFixed(1));
                }
                else { $("#sdcard_used_percent").html("0"); }

                renderFileList($("#sdcardfiles"), data.storage.sdcard.files, "sdcard", 0,
                    function (name) { return name.endsWith(".json") && name.startsWith("backup_config_"); });

                $("#flash_total").html(Number(data.storage.flash.total).toLocaleString());
                $("#flash_used").html(Number(data.storage.flash.used).toLocaleString());

                if (data.storage.flash.total > 0) {
                    $("#flash_used_percent").html(((data.storage.flash.used / data.storage.flash.total) * 100).toFixed(1));
                }
                else { $("#flash_used_percent").html("0"); }

                renderFileList($("#flashfiles"), data.storage.flash.files, "flash", 1,
                    function (name) { return name.endsWith(".json") && (name.startsWith("cfg_") || name.startsWith("upld_")); });

            }).fail(function () {
                showRequestFailed();
            }
            );

        return true;
    });


    $("form").off('submit').on('submit', function (e) {
        e.preventDefault();

        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            data: $(this).serialize(),
            success: function (data) {
                showSuccess();
            },
            error: function (data) {
                showFailure();
            },
        });
    });

    // Restart Controller: wait for the restart like after a firmware upload, then reload
    $("#restartControllerForm").off('submit').on('submit', function (e) {
        e.preventDefault();
        $("#restartControllerForm button").prop('disabled', true);
        $("#restartinfo").text("Restart requested ...");
        var t0 = Date.now();
        $.ajax({ type: 'POST', url: '/post/restartcontroller', data: $(this).serialize(), timeout: 5000 })
            .always(function () {
                setTimeout(ctrlWaitForRestart, 2000, t0, "#restartinfo", function () {
                    $("#restartControllerForm button").prop('disabled', false);
                });
            });
        return false;
    });


    $("#haForm").off('submit').on('submit', function (e) {
        e.preventDefault();

        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            data: $("#haAPI").serialize(),
            success: function (data) {
                showSuccess();
                $("#integration").trigger('click');
            },
            error: function (data) {
                showFailure();
            },
        });
    });


    $("#rulesForm").off('submit').on('submit', function (e) {
        e.preventDefault();
        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            // Filter to only elements which have changed
            data: $("#rulesForm input.rule.modified, #rulesForm select.rule.modified").serialize(),
            success: function (data) {
                showSuccess();
                //Force reload of values to refresh the input boxes/attributes
                loadRelayRules();
            },
            error: function (data) {
                showFailure();
            },
        });
    });

    $("#diybmsCurrentMonitorForm1, #diybmsCurrentMonitorForm2, #diybmsCurrentMonitorForm3, #diybmsCurrentMonitorForm4").off('submit').on('submit', function (e) {
        e.preventDefault();
        currentmonitorSubmitForm(this);
    });

    $("#globalSettingsForm").off('submit').on('submit', function (e) {
        e.preventDefault();

        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            data: $(this).serialize(),
            success: function (data) {
                showSuccess();

                //Allow warning to trigger again
                allowWarningsToReappear([1, 2, 3, 4]);
            },
            error: function (data) {
                showFailure();
            },
        });
    });


    $("#settingsForm").off('submit').on('submit', function (e) {
        e.preventDefault();

        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            data: $(this).serialize(),
            success: function (data) {
                $('#settingConfig').hide();
                showSuccess();

                //Allow warning to trigger again
                allowWarningsToReappear([1, 2, 3, 4]);

            },
            error: function (data) {
                showFailure();
            },
        });
    });

    // Theme is a browser setting: apply and save as soon as it changes, it is not part of the form post
    $("#Theme").on('change', function () {
        applyTheme(this.value);
    });

    $("#displaySettingForm").off('submit').on('submit', function (e) {
        e.preventDefault();

        $.ajax({
            type: $(this).attr('method'),
            url: $(this).attr('action'),
            data: $(this).serialize(),
            success: function (data) {
                DEFAULT_GRAPH_MAX_VOLTAGE = parseFloat($("#VoltageHigh").val());
                DEFAULT_GRAPH_MIN_VOLTAGE = parseFloat($("#VoltageLow").val());
                TFT_SLEEP_SECONDS = parseInt($("#TFTSleep").val(), 10);
                GRAPH_LABELS = parseInt($("#GraphLabels").val(), 10);
                FRIENDLY_NAME = $("#FriendlyName").val().trim();
                showFriendlyName();
                // Apply the label choice to the graph without a page reload
                if (window.g1) {
                    const show = graphLabelsVisible();
                    window.g1.setOption({ series: window.g1.getOption().series.map(() => ({ label: { show } })) });
                }
                const showBank = graphLabelsVisible(graphBankCellCount);
                gBanks.forEach(function (c) {
                    // The marker labels are never shown on these charts
                    const barLabels = ['Voltage', 'BypassTemperature', 'CellTemperature'];
                    c.setOption({ series: c.getOption().series.map((x) => ({ label: { show: showBank && barLabels.includes(x.name) } })) });
                });
                showSuccess();
            },
            error: function (data) {
                showFailure();
            },
        });
    });



    $("#mqttEnabled").on('change', function () {
        if ($(this).is(":checked")) {
            $("#mqttForm").removeAttr("novalidate");
        } else {
            $("#mqttForm").attr("novalidate", "");
        }
    });

    $("#influxEnabled").on('change', function () {
        if ($(this).is(":checked")) {
            $("#influxForm").removeAttr("novalidate");
        } else {
            $("#influxForm").attr("novalidate", "");
        }
    });

    // Append the XSS key to every POST.
    // NOTE: since jQuery 4, prefilters run BEFORE object data is converted to a query
    // string, so options.data can be a plain object, a string, or empty.
    $.ajaxPrefilter(function (options, originalOptions, jqXHR) {
        if (String(options.type || "").toUpperCase() !== 'POST') {
            return;
        }

        if ($.isPlainObject(options.data)) {
            // jQuery converts this to a query string after the prefilters have run
            options.data = $.extend({}, options.data, { xss: XSS_KEY });
            return;
        }

        if (options.data != null && typeof options.data !== "string") {
            // e.g. FormData with processData:false - leave untouched
            return;
        }

        let data = options.data || "";
        options.data = (data.length > 0 ? data + '&' : '') + $.param({ xss: XSS_KEY });
    });

    // Each tile gets a checkbox, only shown on the Tiles page
    $(".stat").prepend('<input type="checkbox" class="tilechk">');

    $(".stat").on('click', function (e) {
        // Tile visibility can only be changed on the Tiles page
        if (!$("body").hasClass("tilesedit") || $(this).hasClass("hide")) {
            return;
        }

        let chk = $(this).find(".tilechk");
        // Clicking the checkbox toggles it natively, clicking the rest of the row toggles it here
        if (!$(e.target).is(chk)) {
            chk.prop("checked", !chk.prop("checked"));
        }
        $(this).toggleClass("vistile", chk.prop("checked"));

        clearTimeout(timer_postTileVisibiltity);
        timer_postTileVisibiltity = setTimeout(postTileVisibiltity, 3500);
    });


    $("#uploadfile").on('click', function () { $("#uploadfile_sel").trigger('click'); });
    $("#uploadfile_sel").on('change', function () { upload_file(); });

    $("#homePage").show();

    $("#usedhcp").on('click', function () {
        $("#new_ip").val("");
        $("#new_netmask").val("");
        $("#new_gw").val("");
        $("#new_dns1").val("");
        $("#new_dns2").val("");
        $("#usedhcpsubmit").trigger('click');
    });


    //Redraw graph if one of the values changes (and focus lost)
    $("#chargecurrent")
        .add("#cellminmv")
        .add("#cellmaxmv")
        .add("#kneemv")
        .add("#cellmaxspikemv")
        .add("#cur_val1")
        .add("#cur_val2").on('focusout', function () {
            DrawChargingGraph();
        });

    $("#chargecurrent")
        .add("#cellminmv")
        .add("#cellmaxmv")
        .add("#kneemv")
        .add("#cellmaxspikemv")
        .add("#cur_val1")
        .add("#cur_val2").on('change', function () {
            DrawChargingGraph();
        });

    //On page ready
    queryBMS();

    //Automatically open correct sub-page based on hash
    let hash = $(location).attr('hash');
    switch (hash) {
        case "#tiles":
        case "#modules":
        case "#rules":
        case "#settings":
        case "#charging":
        case "#integration":
        case "#currentmonitor":
        case "#storage":
        case "#avrprogrammer":
        case "#utility":
        case "#history":
            $(hash).trigger('click');
            break;
    }

}); // end $(function ()
