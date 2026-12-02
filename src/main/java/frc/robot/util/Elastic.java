package frc.robot.util;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringTopic;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Utility class for sending notifications and controlling the Elastic dashboard.
 *
 * <p>Based on ElasticLib from Gold872/elastic-dashboard. This class provides methods to send
 * notifications to the Elastic dashboard and control tab selection.
 *
 * @see <a href="https://github.com/Gold872/elastic-dashboard">Elastic Dashboard</a>
 */
public final class Elastic {
    private static final ObjectMapper objectMapper = new ObjectMapper();

    private static final StringTopic notificationTopic =
            NetworkTableInstance.getDefault().getStringTopic("/Elastic/RobotNotifications");

    private static final StringPublisher notificationPublisher =
            notificationTopic.publish(
                    PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));

    private static final StringTopic selectedTabTopic =
            NetworkTableInstance.getDefault().getStringTopic("/Elastic/SelectedTab");

    private static final StringPublisher selectedTabPublisher =
            selectedTabTopic.publish(PubSubOption.sendAll(true));

    private static final StringTopic layoutTopic =
            NetworkTableInstance.getDefault().getStringTopic("/Elastic/RobotLayout");

    private static final StringPublisher layoutPublisher =
            layoutTopic.publish(PubSubOption.sendAll(true));

    private Elastic() {}

    /**
     * Reads the Elastic layout JSON from the deploy directory and publishes it to NetworkTables.
     * This enables the "Download layout from robot" button in Elastic Dashboard on any driver
     * station.
     *
     * <p>Call this once during robot initialization (e.g., in {@code robotInit()}).
     */
    public static void sendLayout() {
        try {
            Path layoutPath =
                    Path.of(
                            Filesystem.getDeployDirectory().getAbsolutePath(),
                            "elastic-layout.json");
            String layoutJson = Files.readString(layoutPath);
            layoutPublisher.set(layoutJson);
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    /**
     * Sends a notification to the Elastic dashboard. Notifications appear as pop-ups and can
     * display information, warnings, or errors to the driver.
     *
     * @param notification the notification to send
     */
    public static void sendNotification(Notification notification) {
        try {
            notificationPublisher.set(objectMapper.writeValueAsString(notification));
        } catch (JsonProcessingException e) {
            e.printStackTrace();
        }
    }

    /**
     * Selects a tab on the Elastic dashboard by name.
     *
     * @param tabName the name of the tab to select
     */
    public static void selectTab(String tabName) {
        selectedTabPublisher.set(tabName);
    }

    /**
     * Selects a tab on the Elastic dashboard by index.
     *
     * @param tabIndex the index of the tab to select (0-based)
     */
    public static void selectTab(int tabIndex) {
        selectedTabPublisher.set(Integer.toString(tabIndex));
    }

    /** Notification severity levels for Elastic dashboard notifications. */
    public enum NotificationLevel {
        INFO,
        WARNING,
        ERROR
    }

    /**
     * Represents a notification that can be sent to the Elastic dashboard.
     *
     * <p>Use method chaining to configure the notification:
     *
     * <pre>{@code
     * Elastic.sendNotification(
     *     new Elastic.Notification()
     *         .withLevel(NotificationLevel.WARNING)
     *         .withTitle("Low Battery")
     *         .withDescription("Battery voltage is below 11V")
     *         .withDisplaySeconds(5.0)
     * );
     * }</pre>
     */
    public static class Notification {
        @JsonProperty("level")
        private NotificationLevel level = NotificationLevel.INFO;

        @JsonProperty("title")
        private String title = "";

        @JsonProperty("description")
        private String description = "";

        @JsonProperty("displayTime")
        private long displayTimeMs = 3000;

        @JsonProperty("width")
        private double width = 350;

        @JsonProperty("height")
        private double height = -1; // -1 means auto-size

        /** Creates a new notification with default values. */
        public Notification() {}

        /**
         * Sets the notification level.
         *
         * @param level the severity level (INFO, WARNING, or ERROR)
         * @return this notification for method chaining
         */
        public Notification withLevel(NotificationLevel level) {
            this.level = level;
            return this;
        }

        /**
         * Sets the notification title.
         *
         * @param title the title text
         * @return this notification for method chaining
         */
        public Notification withTitle(String title) {
            this.title = title;
            return this;
        }

        /**
         * Sets the notification description.
         *
         * @param description the description text
         * @return this notification for method chaining
         */
        public Notification withDescription(String description) {
            this.description = description;
            return this;
        }

        /**
         * Sets the display duration in seconds.
         *
         * @param seconds how long to display the notification
         * @return this notification for method chaining
         */
        public Notification withDisplaySeconds(double seconds) {
            this.displayTimeMs = (long) (seconds * 1000);
            return this;
        }

        /**
         * Sets the notification width in pixels.
         *
         * @param width the width in pixels
         * @return this notification for method chaining
         */
        public Notification withWidth(double width) {
            this.width = width;
            return this;
        }

        /**
         * Sets the notification height in pixels. Use -1 for auto-sizing.
         *
         * @param height the height in pixels, or -1 for auto
         * @return this notification for method chaining
         */
        public Notification withHeight(double height) {
            this.height = height;
            return this;
        }

        /**
         * Enables automatic height sizing based on content.
         *
         * @return this notification for method chaining
         */
        public Notification withAutoHeight() {
            this.height = -1;
            return this;
        }
    }
}
